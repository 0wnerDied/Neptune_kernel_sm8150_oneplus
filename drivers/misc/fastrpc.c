// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2018, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <linux/bitmap.h>
#include <linux/completion.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-buf/ion-cdsp.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/hashtable.h>
#include <linux/iommu.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mmap_lock.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of.h>
#include <linux/oneplus/sm8150.h>
#include <linux/platform_device.h>
#include <linux/sort.h>
#include <linux/of_platform.h>
#include <linux/rpmsg.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/srcu.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <uapi/misc/fastrpc.h>
#include <linux/of_reserved_mem.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/bitops.h>
#include <linux/compiler.h>
#include <linux/xarray.h>

#include "fastrpc-legacy.h"

#define ADSP_DOMAIN_ID (0)
#define MDSP_DOMAIN_ID (1)
#define SDSP_DOMAIN_ID (2)
#define CDSP_DOMAIN_ID (3)
#define GDSP_DOMAIN_ID (4)
#define FASTRPC_MAX_SESSIONS	14
#define FASTRPC_MAX_VMIDS	16
#define FASTRPC_ALIGN		128
#define FASTRPC_MAX_FDLIST	16
#define FASTRPC_MAX_CRCLIST	64
#define FASTRPC_CTX_MAX (256)
#define FASTRPC_INIT_HANDLE	1
#define FASTRPC_DSP_UTILITIES_HANDLE	2
#define FASTRPC_DSP_LISTENER_HANDLE	3
/*
 * Maximum handle value for static handles.
 * Static handles are pre-defined, fixed numeric values statically assigned
 * in the IDL file or FastRPC framework.
 */
#define FASTRPC_MAX_STATIC_HANDLE (20)
#define FASTRPC_CTXID_MASK GENMASK(15, 8)
/* Sequence number occupies bits 63:16 of the ctxid / message context */
#define FASTRPC_CTXID_SEQ_SHIFT	16
#define FASTRPC_CTXID_SEQ_MASK	GENMASK_ULL(63, 16)

/*
 * Newer DSP firmware implements a PD (Protection Domain) notification
 * framework that sends PD state notifications upon request. The PD exit
 * notification is unconditionally sent by the DSP with this fixed sentinel
 * in the context field rather than the context of an outstanding invocation.
 * Since the fastrpc driver does not support the DSP PD notification framework,
 * this message must be dropped rather than matched against the context table.
 */
#define FASTRPC_DSP_PD_NOTIFY_CTX	0xABCDABCD

#define INIT_FILELEN_MAX (2 * 1024 * 1024)
#define INIT_FILE_NAMELEN_MAX (128)
#define INIT_LEGACY_MEMLEN_MAX (8 * 1024 * 1024)
#define FASTRPC_LEGACY_MAX_MAP_SIZE 0x78000000
#define FASTRPC_LEGACY_PERF_NUM_KEYS 12
#define FASTRPC_STACK_ARGS	16
#define FASTRPC_CACHED_BUFS	4
#define FASTRPC_CACHED_BUF_SIZE	SZ_4K
#define FASTRPC_DEVICE_NAME	"fastrpc"

/* Add memory to static PD pool, protection thru XPU */
#define ADSP_MMAP_HEAP_ADDR  4
/* MAP static DMA buffer on DSP User PD */
#define ADSP_MMAP_DMA_BUFFER  6
/* Add memory to userPD pool, for user heap */
#define ADSP_MMAP_ADD_PAGES 0x1000
/* Add memory to userPD pool, for LLC heap */
#define ADSP_MMAP_ADD_PAGES_LLC 0x3000

#define DSP_UNSUPPORTED_API (0x80000414)
/* MAX NUMBER of DSP ATTRIBUTES SUPPORTED */
#define FASTRPC_MAX_DSP_ATTRIBUTES (256)
#define FASTRPC_MAX_DSP_ATTRIBUTES_LEN (sizeof(u32) * FASTRPC_MAX_DSP_ATTRIBUTES)

/* Retrives number of input buffers from the scalars parameter */
#define REMOTE_SCALARS_INBUFS(sc)	(((sc) >> 16) & 0x0ff)

/* Retrives number of output buffers from the scalars parameter */
#define REMOTE_SCALARS_OUTBUFS(sc)	(((sc) >> 8) & 0x0ff)

/* Retrives number of input handles from the scalars parameter */
#define REMOTE_SCALARS_INHANDLES(sc)	(((sc) >> 4) & 0x0f)

/* Retrives number of output handles from the scalars parameter */
#define REMOTE_SCALARS_OUTHANDLES(sc)	((sc) & 0x0f)

#define REMOTE_SCALARS_LENGTH(sc)	(REMOTE_SCALARS_INBUFS(sc) +   \
					 REMOTE_SCALARS_OUTBUFS(sc) +  \
					 REMOTE_SCALARS_INHANDLES(sc)+ \
					 REMOTE_SCALARS_OUTHANDLES(sc))
#define FASTRPC_BUILD_SCALARS(attr, method, in, out, oin, oout)  \
				(((attr & 0x07) << 29) |		\
				((method & 0x1f) << 24) |	\
				((in & 0xff) << 16) |		\
				((out & 0xff) <<  8) |		\
				((oin & 0x0f) <<  4) |		\
				(oout & 0x0f))

#define FASTRPC_SCALARS(method, in, out) \
		FASTRPC_BUILD_SCALARS(0, method, in, out, 0, 0)

#define FASTRPC_CREATE_PROCESS_NARGS	6
#define FASTRPC_CREATE_STATIC_PROCESS_NARGS	3
/* Remote Method id table */
#define FASTRPC_RMID_INIT_ATTACH	0
#define FASTRPC_RMID_INIT_RELEASE	1
#define FASTRPC_RMID_INIT_MMAP		4
#define FASTRPC_RMID_INIT_MUNMAP	5
#define FASTRPC_RMID_INIT_CREATE	6
#define FASTRPC_RMID_INIT_CREATE_ATTR	7
#define FASTRPC_RMID_INIT_CREATE_STATIC	8
#define FASTRPC_RMID_INIT_MEM_MAP      10
#define FASTRPC_RMID_INIT_MEM_UNMAP    11

/* Protection Domain(PD) ids */
#define ROOT_PD		(0)
#define USER_PD		(1)
#define SENSORS_PD	(2)

#define miscdev_to_fdevice(d) container_of(d, struct fastrpc_device, miscdev)

struct fastrpc_phy_page {
	dma_addr_t addr;	/* dma address */
	u64 size;		/* size of contiguous region */
};

struct fastrpc_invoke_buf {
	u32 num;		/* number of contiguous regions */
	u32 pgidx;		/* index to start of contiguous region */
};

struct fastrpc_remote_dmahandle {
	s32 fd;		/* dma handle fd */
	u32 offset;	/* dma handle offset */
	u32 len;	/* dma handle length */
};

struct fastrpc_remote_buf {
	u64 pv;		/* buffer pointer */
	u64 len;	/* length of buffer */
};

union fastrpc_remote_arg {
	struct fastrpc_remote_buf buf;
	struct fastrpc_remote_dmahandle dma;
};

struct fastrpc_mmap_rsp_msg {
	u64 vaddr;
};

struct fastrpc_mmap_req_msg {
	s32 client_id;
	u32 flags;
	u64 vaddr;
	s32 num;
};

struct fastrpc_mem_map_req_msg {
	s32 client_id;
	s32 fd;
	s32 offset;
	u32 flags;
	u64 vaddrin;
	s32 num;
	s32 data_len;
};

struct fastrpc_munmap_req_msg {
	s32 client_id;
	u64 vaddr;
	u64 size;
};

struct fastrpc_mem_unmap_req_msg {
	s32 client_id;
	s32 fd;
	u64 vaddrin;
	u64 len;
};

struct fastrpc_msg {
	int client_id;		/* process client id */
	int tid;		/* thread id */
	u64 ctx;		/* invoke caller context */
	u32 handle;	/* handle to invoke */
	u32 sc;		/* scalars structure describing the data */
	dma_addr_t addr;	/* dma address */
	u64 size;		/* size of contiguous region */
};

struct fastrpc_invoke_rsp {
	u64 ctx;		/* invoke caller context */
	int retval;		/* invoke return value */
};

struct fastrpc_buf_overlap {
	u64 start;
	u64 end;
	int raix;
	u64 mstart;
	u64 mend;
	u64 offset;
	u64 payload_offset;
};

struct fastrpc_buf {
	struct fastrpc_user *fl;
	struct dma_buf *dmabuf;
	struct device *dev;
	void *virt;
	dma_addr_t dma_addr;
	u64 size;
	/* Lock for dma buf attachments */
	struct mutex lock;
	struct list_head attachments;
	/* mmap support */
	struct list_head node; /* list of user requested mmaps */
	uintptr_t raddr;
};

struct fastrpc_dma_buf_attachment {
	struct device *dev;
	struct sg_table sgt;
	struct list_head node;
};

struct fastrpc_map {
	struct list_head node;
	struct hlist_node fd_node;
	struct fastrpc_user *fl;
	int fd;
	struct dma_buf *buf;
	struct sg_table *table;
	struct dma_buf_attachment *attach;
	dma_addr_t dma_addr;
	u64 size;
	void *va;
	u64 len;
	u64 raddr;
	u32 attr;
	bool is_handle;
	bool dsp_owned;
	bool legacy_mmap;
	bool keep_map;
	struct kref refcount;
};

enum fastrpc_legacy_perf_key {
	FASTRPC_PERF_COUNT,
	FASTRPC_PERF_FLUSH,
	FASTRPC_PERF_MAP,
	FASTRPC_PERF_COPY,
	FASTRPC_PERF_RPMSG,
	FASTRPC_PERF_GET_ARGS,
	FASTRPC_PERF_PUT_ARGS,
	FASTRPC_PERF_INVALIDATE,
	FASTRPC_PERF_INVOKE,
	FASTRPC_PERF_TID,
};

struct fastrpc_legacy_perf {
	atomic64_t values[FASTRPC_PERF_TID + 1];
};

struct fastrpc_invoke_ctx {
	int nscalars;
	int nbufs;
	int retval;
	u32 sc;
	u64 *fdlist;
	u32 *crc;
	u64 ctxid;
	u64 msg_sz;
	/* Protected by cctx->lock, owns a reference until DSP completion. */
	bool response_pending;
	bool response_done;
	bool interrupted;
	bool wake_held;
	bool sent;
	struct kref refcount;
	struct completion work;
	struct work_struct put_work;
	struct fastrpc_msg msg;
	struct fastrpc_user *fl;
	struct fastrpc_map **maps;
	struct fastrpc_legacy_perf *perf;
	struct fastrpc_buf *buf;
	const struct fastrpc_invoke_args *args;
	struct fastrpc_buf_overlap *olaps;
	struct fastrpc_channel_ctx *cctx;
	struct fastrpc_map *inline_maps[FASTRPC_STACK_ARGS];
	struct fastrpc_buf_overlap inline_olaps[FASTRPC_STACK_ARGS];
};

struct fastrpc_session_ctx {
	struct device *dev;
	int sid;
	bool used;
	bool valid;
	bool iommu_mapped;
};

struct fastrpc_soc_data {
	u32 sid_pos;
	u32 dma_addr_bits_cdsp;
	u32 dma_addr_bits_default;
	bool iova_has_sid;
};

struct fastrpc_channel_ctx {
	int domain_id;
	int sesscount;
	int vmcount;
	struct qcom_scm_vmperm vmperms[FASTRPC_MAX_VMIDS];
	struct device *dev;
	struct rpmsg_device *rpdev;
	/* Protects cctx->rpdev lifetime across concurrent RPMsg sends and removal. */
	struct srcu_struct rpmsg_srcu;
	struct fastrpc_session_ctx session[FASTRPC_MAX_SESSIONS];
	spinlock_t lock;
	struct fastrpc_invoke_ctx *ctx_table[FASTRPC_CTX_MAX];
	DECLARE_BITMAP(ctx_bitmap, FASTRPC_CTX_MAX);
	unsigned int ctx_cursor;
	/* Per-channel sequence counter; incremented under cctx->lock */
	u64 ctx_seq;
	struct list_head orphaned_users;
	struct kref refcount;
	/* Flag if dsp attributes are cached */
	bool valid_attributes;
	/* Serializes one-time DSP capability queries. */
	struct mutex attr_lock;
	/* Flag if audio PD init mem was allocated */
	bool audio_init_mem;
	/* Serializes audio heap handoff across session files. */
	struct mutex audio_lock;
	/* Audio PD reserved remote heap region */
	phys_addr_t remote_heap_addr;
	u64 remote_heap_size;
	u32 dsp_attributes[FASTRPC_MAX_DSP_ATTRIBUTES];
	struct fastrpc_device *secure_fdevice;
	struct fastrpc_device *fdevice;
	bool secure;
	bool unsigned_support;
	const struct fastrpc_soc_data *soc_data;
};

struct fastrpc_device {
	struct fastrpc_channel_ctx *cctx;
	struct miscdevice miscdev;
	bool secure;
};

struct fastrpc_user {
	struct list_head orphan;
	struct list_head maps;
	DECLARE_HASHTABLE(map_hash, 6);
	struct list_head mmaps;

	struct fastrpc_channel_ctx *cctx;
	struct fastrpc_session_ctx *sctx;
	struct fastrpc_buf *init_mem;
	struct fastrpc_buf *cached_bufs[FASTRPC_CACHED_BUFS];
	unsigned long cached_buf_in_use;
	struct wakeup_source *wake_source;
	unsigned int wake_users;
	struct xarray perf;

	int client_id;
	int pd;
	bool is_secure_dev;
	bool legacy;
	bool dsp_initialized;
	bool cdsp_nomap_allowed;
	bool wake_enabled;
	bool profile;
	/* Lock for lists */
	spinlock_t lock;
	/* Lock for legacy wakeup source state (irqsave-safe inside cctx->lock) */
	spinlock_t wake_lock;
	/* lock for allocations */
	struct mutex mutex;
	/* Reference count */
	struct kref refcount;
};

struct fastrpc_remote_heap_state {
	phys_addr_t addr;
	u64 size;
	u64 vmids;
	bool assigned;
};

static DEFINE_MUTEX(fastrpc_legacy_lock);
static struct fastrpc_channel_ctx *fastrpc_legacy_channels[CDSP_DOMAIN_ID + 1];
static bool fastrpc_legacy_enabled;
static DEFINE_MUTEX(fastrpc_remote_heap_lock);
static struct fastrpc_remote_heap_state fastrpc_remote_heaps[GDSP_DOMAIN_ID + 1];
static struct kmem_cache *fastrpc_ctx_cache;
static struct workqueue_struct *fastrpc_workqueue;

/* Extract SMMU PA from consolidated IOVA */
static inline dma_addr_t fastrpc_ipa_to_dma_addr(struct fastrpc_channel_ctx *cctx, dma_addr_t iova)
{
	if (cctx->soc_data->iova_has_sid)
		return iova;
	if (!cctx->soc_data->sid_pos)
		return 0;
	return iova & GENMASK_ULL(cctx->soc_data->sid_pos - 1, 0);
}

/*
 * Prepare the consolidated iova to send to DSP by prepending the SID
 * to smmu PA at the appropriate position
 */
static inline u64 fastrpc_sid_offset(struct fastrpc_channel_ctx *cctx,
				     struct fastrpc_session_ctx *sctx)
{
	if (cctx->soc_data->iova_has_sid)
		return 0;
	return (u64)sctx->sid << cctx->soc_data->sid_pos;
}

static bool fastrpc_valid_iova(struct fastrpc_user *fl, dma_addr_t addr)
{
	const struct fastrpc_soc_data *soc = fl->cctx->soc_data;

	return !soc->iova_has_sid || (u64)addr >> soc->sid_pos == fl->sctx->sid;
}

static void fastrpc_free_map(struct kref *ref)
{
	struct fastrpc_map *map;
	struct fastrpc_user *fl;

	map = container_of(ref, struct fastrpc_map, refcount);
	fl = map->fl;

	if (fl) {
		spin_lock(&fl->lock);
		if (!list_empty(&map->node))
			list_del_init(&map->node);
		if (!hlist_unhashed(&map->fd_node))
			hash_del(&map->fd_node);
		spin_unlock(&fl->lock);
		map->fl = NULL;
	}

	if (map->table) {
		if (map->attr & FASTRPC_ATTR_SECUREMAP) {
			struct qcom_scm_vmperm perm;
			int vmid = fl->cctx->vmperms[0].vmid;
			u64 src_perms = BIT(QCOM_SCM_VMID_HLOS) | BIT(vmid);
			int err = 0;

			perm.vmid = QCOM_SCM_VMID_HLOS;
			perm.perm = QCOM_SCM_PERM_RWX;
			err = qcom_scm_assign_mem(map->dma_addr, map->len,
				&src_perms, &perm, 1);
			if (err) {
				dev_err(fl->sctx->dev,
					"Failed to assign memory dma_addr %pad size 0x%llx err %d\n",
					&map->dma_addr, map->len, err);
				return;
			}
		}
		dma_buf_unmap_attachment_unlocked(map->attach, map->table,
						  DMA_BIDIRECTIONAL);
		dma_buf_detach(map->buf, map->attach);
	}
	dma_buf_put(map->buf);
	kfree(map);
}

static void fastrpc_map_put(struct fastrpc_map *map)
{
	if (map)
		kref_put(&map->refcount, fastrpc_free_map);
}

static int fastrpc_map_get(struct fastrpc_map *map)
{
	if (!map)
		return -ENOENT;

	return kref_get_unless_zero(&map->refcount) ? 0 : -ENOENT;
}

static int fastrpc_map_lookup(struct fastrpc_user *fl, int fd,
			      struct fastrpc_map **ppmap, bool take_ref)
{
	struct fastrpc_map *map;
	struct dma_buf *buf;
	int ret = -ENOENT;

	if (fd < 0)
		return -EBADF;

	buf = dma_buf_get(fd);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	spin_lock(&fl->lock);
	hash_for_each_possible(fl->map_hash, map, fd_node, fd) {
		if (map->fd != fd || map->buf != buf || map->is_handle)
			continue;

		if (take_ref && fastrpc_map_get(map))
			continue;

		*ppmap = map;
		ret = 0;
		break;
	}
	spin_unlock(&fl->lock);

	dma_buf_put(buf);

	return ret;
}

static void fastrpc_put_dsp_fds(struct fastrpc_invoke_ctx *ctx)
{
	struct fastrpc_user *fl = ctx->fl;
	struct fastrpc_map *map, *iter;
	int i;

	if (!ctx->sent || ctx->retval == -EPIPE || !ctx->fdlist)
		return;

	dma_rmb();
	for (i = 0; i < FASTRPC_MAX_FDLIST && ctx->fdlist[i]; i++) {
		int fd = (int)ctx->fdlist[i];

		if (fd < 0)
			continue;
		map = NULL;
		spin_lock(&fl->lock);
		hash_for_each_possible(fl->map_hash, iter, fd_node, fd) {
			if (iter->dsp_owned && iter->fd == fd) {
				iter->dsp_owned = false;
				map = iter;
				break;
			}
		}
		spin_unlock(&fl->lock);
		fastrpc_map_put(map);
	}
}

static void fastrpc_buf_free(struct fastrpc_buf *buf)
{
	if (!buf)
		return;

	dma_free_coherent(buf->dev, buf->size, buf->virt,
			  fastrpc_ipa_to_dma_addr(buf->fl->cctx, buf->dma_addr));
	kfree(buf);
}

static int __fastrpc_buf_alloc(struct fastrpc_user *fl, struct device *dev,
			     u64 size, struct fastrpc_buf **obuf)
{
	struct fastrpc_buf *buf;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return -ENOMEM;

	INIT_LIST_HEAD(&buf->attachments);
	INIT_LIST_HEAD(&buf->node);
	mutex_init(&buf->lock);

	buf->fl = fl;
	buf->virt = NULL;
	buf->dma_addr = 0;
	buf->size = size;
	buf->dev = dev;
	buf->raddr = 0;

	buf->virt = dma_alloc_coherent(dev, buf->size, &buf->dma_addr,
				       GFP_KERNEL);
	if (!buf->virt) {
		mutex_destroy(&buf->lock);
		kfree(buf);
		return -ENOMEM;
	}

	*obuf = buf;

	return 0;
}

static int fastrpc_buf_alloc(struct fastrpc_user *fl, struct device *dev,
			     u64 size, struct fastrpc_buf **obuf)
{
	int ret;
	struct fastrpc_buf *buf;

	ret = __fastrpc_buf_alloc(fl, dev, size, obuf);
	if (ret)
		return ret;

	buf = *obuf;

	if (!fastrpc_valid_iova(fl, buf->dma_addr)) {
		fastrpc_buf_free(buf);
		*obuf = NULL;
		return -ERANGE;
	}
	if (fl->sctx && fl->sctx->sid)
		buf->dma_addr += fastrpc_sid_offset(fl->cctx, fl->sctx);

	return 0;
}

static void fastrpc_channel_ctx_free(struct kref *ref)
{
	struct fastrpc_channel_ctx *cctx;

	cctx = container_of(ref, struct fastrpc_channel_ctx, refcount);

	cleanup_srcu_struct(&cctx->rpmsg_srcu);
	mutex_destroy(&cctx->attr_lock);
	mutex_destroy(&cctx->audio_lock);
	put_device(cctx->dev);
	kfree(cctx);
}

static void fastrpc_channel_ctx_get(struct fastrpc_channel_ctx *cctx)
{
	kref_get(&cctx->refcount);
}

static void fastrpc_channel_ctx_put(struct fastrpc_channel_ctx *cctx)
{
	kref_put(&cctx->refcount, fastrpc_channel_ctx_free);
}

static void fastrpc_channel_ctx_put_devres(void *data)
{
	fastrpc_channel_ctx_put(data);
}

static void fastrpc_user_free(struct kref *ref)
{
	struct fastrpc_user *fl = container_of(ref, struct fastrpc_user, refcount);
	struct fastrpc_channel_ctx *cctx = fl->cctx;
	struct fastrpc_map *map, *m;
	struct fastrpc_buf *buf, *b;
	struct fastrpc_legacy_perf *perf;
	LIST_HEAD(mmaps);
	unsigned long tid;
	unsigned long flags;
	int i;

	fastrpc_buf_free(fl->init_mem);
	for (i = 0; i < FASTRPC_CACHED_BUFS; i++)
		fastrpc_buf_free(fl->cached_bufs[i]);

	list_for_each_entry_safe(map, m, &fl->maps, node) {
		if (map->legacy_mmap && map->keep_map)
			fastrpc_map_put(map);
		fastrpc_map_put(map);
	}

	spin_lock(&fl->lock);
	list_splice_init(&fl->mmaps, &mmaps);
	spin_unlock(&fl->lock);

	list_for_each_entry_safe(buf, b, &mmaps, node) {
		list_del(&buf->node);
		fastrpc_buf_free(buf);
	}

	if (cctx) {
		spin_lock_irqsave(&cctx->lock, flags);
		fl->sctx->used = false;
		spin_unlock_irqrestore(&cctx->lock, flags);
		put_device(fl->sctx->dev);
		fastrpc_channel_ctx_put(cctx);
	}
	xa_for_each(&fl->perf, tid, perf)
		kfree(perf);
	xa_destroy(&fl->perf);
	mutex_destroy(&fl->mutex);
	kfree(fl);
}

static void fastrpc_user_get(struct fastrpc_user *fl)
{
	kref_get(&fl->refcount);
}

static void fastrpc_user_put(struct fastrpc_user *fl)
{
	kref_put(&fl->refcount, fastrpc_user_free);
}

static struct fastrpc_legacy_perf *fastrpc_legacy_perf_current(struct fastrpc_user *fl)
{
	unsigned long tid = task_pid_nr(current);
	struct fastrpc_legacy_perf *perf, *existing;

	if (!READ_ONCE(fl->profile))
		return NULL;
	perf = xa_load(&fl->perf, tid);
	if (perf)
		return perf;
	perf = kzalloc_obj(*perf);
	if (!perf)
		return NULL;
	atomic64_set(&perf->values[FASTRPC_PERF_TID], tid);
	existing = xa_cmpxchg(&fl->perf, tid, NULL, perf, GFP_KERNEL);
	if (existing) {
		kfree(perf);
		return xa_is_err(existing) ? NULL : existing;
	}
	return perf;
}

static u64 fastrpc_perf_start(struct fastrpc_invoke_ctx *ctx)
{
	return ctx->perf ? ktime_get_ns() : 0;
}

static void fastrpc_perf_add(struct fastrpc_invoke_ctx *ctx, enum fastrpc_legacy_perf_key key,
			     u64 start)
{
	if (ctx->perf)
		atomic64_add(ktime_get_ns() - start, &ctx->perf->values[key]);
}

static void fastrpc_payload_buf_put(struct fastrpc_user *fl, struct fastrpc_buf *buf)
{
	int i;

	if (!buf)
		return;
	for (i = 0; i < FASTRPC_CACHED_BUFS; i++) {
		if (buf == READ_ONCE(fl->cached_bufs[i])) {
			clear_bit_unlock(i, &fl->cached_buf_in_use);
			return;
		}
	}
	fastrpc_buf_free(buf);
}

static int fastrpc_payload_buf_get(struct fastrpc_invoke_ctx *ctx, u64 pkt_size,
				   bool *reused)
{
	struct fastrpc_user *fl = ctx->fl;
	struct device *dev = fl->sctx->sid ? fl->sctx->dev : ctx->cctx->dev;
	struct fastrpc_buf *buf;
	int err, i;

	*reused = false;
	if (pkt_size <= FASTRPC_CACHED_BUF_SIZE) {
		for (i = 0; i < FASTRPC_CACHED_BUFS; i++) {
			if (test_and_set_bit(i, &fl->cached_buf_in_use))
				continue;

			buf = READ_ONCE(fl->cached_bufs[i]);
			if (!buf) {
				if (fl->sctx->sid)
					err = fastrpc_buf_alloc(fl, dev,
								FASTRPC_CACHED_BUF_SIZE, &buf);
				else
					err = __fastrpc_buf_alloc(fl, dev,
								  FASTRPC_CACHED_BUF_SIZE, &buf);
				if (err) {
					clear_bit_unlock(i, &fl->cached_buf_in_use);
					return err;
				}
				WRITE_ONCE(fl->cached_bufs[i], buf);
			} else {
				*reused = true;
			}
			ctx->buf = buf;
			return 0;
		}
	}

	if (fl->sctx->sid)
		return fastrpc_buf_alloc(fl, dev, pkt_size, &ctx->buf);
	return __fastrpc_buf_alloc(fl, dev, pkt_size, &ctx->buf);
}

static inline void fastrpc_ctx_retire_locked(struct fastrpc_invoke_ctx *ctx)
{
	struct fastrpc_channel_ctx *cctx = ctx->cctx;
	unsigned int slot = FIELD_GET(FASTRPC_CTXID_MASK, ctx->ctxid);

	lockdep_assert_held(&cctx->lock);

	if (cctx->ctx_table[slot] == ctx) {
		cctx->ctx_table[slot] = NULL;
		clear_bit(slot, cctx->ctx_bitmap);
	}
}

static void fastrpc_context_free(struct kref *ref)
{
	struct fastrpc_invoke_ctx *ctx;
	struct fastrpc_channel_ctx *cctx;
	struct fastrpc_user *fl;
	int i;

	ctx = container_of(ref, struct fastrpc_invoke_ctx, refcount);
	cctx = ctx->cctx;
	fl = ctx->fl;

	fastrpc_put_dsp_fds(ctx);
	for (i = 0; i < ctx->nbufs; i++)
		fastrpc_map_put(ctx->maps[i]);
	for (; i < ctx->nscalars; i++) {
		struct fastrpc_map *map = ctx->maps[i];
		bool put = false;

		if (!map)
			continue;
		if (!ctx->sent || ctx->retval == -EPIPE) {
			spin_lock(&fl->lock);
			put = map->dsp_owned;
			map->dsp_owned = false;
			spin_unlock(&fl->lock);
		}
		if (put)
			fastrpc_map_put(map);
		fastrpc_map_put(map);
	}

	fastrpc_payload_buf_put(fl, ctx->buf);

	if (ctx->maps && ctx->maps != ctx->inline_maps)
		kfree(ctx->maps);
	kmem_cache_free(fastrpc_ctx_cache, ctx);

	/* Release the reference taken in fastrpc_context_alloc() */
	fastrpc_user_put(fl);
	fastrpc_channel_ctx_put(cctx);
}

static void fastrpc_context_get(struct fastrpc_invoke_ctx *ctx)
{
	kref_get(&ctx->refcount);
}

static void fastrpc_context_put(struct fastrpc_invoke_ctx *ctx)
{
	kref_put(&ctx->refcount, fastrpc_context_free);
}

static void fastrpc_context_put_wq(struct work_struct *work)
{
	struct fastrpc_invoke_ctx *ctx =
			container_of(work, struct fastrpc_invoke_ctx, put_work);

	fastrpc_context_put(ctx);
}

#define CMP(aa, bb) ((aa) == (bb) ? 0 : (aa) < (bb) ? -1 : 1)
static int olaps_cmp(const void *a, const void *b)
{
	struct fastrpc_buf_overlap *pa = (struct fastrpc_buf_overlap *)a;
	struct fastrpc_buf_overlap *pb = (struct fastrpc_buf_overlap *)b;
	/* sort with lowest starting buffer first */
	int st = CMP(pa->start, pb->start);
	/* sort with highest ending buffer first */
	int ed = CMP(pb->end, pa->end);

	return st == 0 ? ed : st;
}

static int fastrpc_get_buff_overlaps(struct fastrpc_invoke_ctx *ctx, bool kernel)
{
	u64 max_end = 0;
	int i, olaps_count = 0;

	for (i = 0; i < ctx->nbufs; ++i) {
		ctx->olaps[i].raix = i;
		if (ctx->maps[i] || !ctx->args[i].length)
			continue;
		if (!kernel && !access_ok(u64_to_user_ptr(ctx->args[i].ptr), ctx->args[i].length))
			return -EFAULT;
		ctx->olaps[i].start = ctx->args[i].ptr;
		if (check_add_overflow(ctx->args[i].ptr, ctx->args[i].length, &ctx->olaps[i].end))
			return -EINVAL;
		ctx->olaps[i].mstart = ctx->olaps[i].start;
		ctx->olaps[i].mend = ctx->olaps[i].end;
		olaps_count++;
	}

	if (olaps_count <= 1)
		return 0;

	sort(ctx->olaps, ctx->nbufs, sizeof(*ctx->olaps), olaps_cmp, NULL);

	for (i = 0; i < ctx->nbufs; ++i) {
		/* Falling inside previous range */
		if (ctx->olaps[i].start < max_end) {
			ctx->olaps[i].mstart = max_end;
			ctx->olaps[i].mend = ctx->olaps[i].end;
			ctx->olaps[i].offset = max_end - ctx->olaps[i].start;

			if (ctx->olaps[i].end > max_end) {
				max_end = ctx->olaps[i].end;
			} else {
				ctx->olaps[i].mend = 0;
				ctx->olaps[i].mstart = 0;
			}

		} else  {
			ctx->olaps[i].mend = ctx->olaps[i].end;
			ctx->olaps[i].mstart = ctx->olaps[i].start;
			ctx->olaps[i].offset = 0;
			max_end = ctx->olaps[i].end;
		}
	}
	return 0;
}

static struct fastrpc_invoke_ctx *fastrpc_context_alloc(
			struct fastrpc_user *user, u32 sc, int pd,
			const struct fastrpc_invoke_args *args)
{
	struct fastrpc_channel_ctx *cctx = user->cctx;
	struct fastrpc_invoke_ctx *ctx;
	u32 nscalars = REMOTE_SCALARS_LENGTH(sc);
	unsigned long flags, slot;
	u64 seq;

	ctx = kmem_cache_zalloc(fastrpc_ctx_cache, GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);

	ctx->fl = user;
	ctx->perf = fastrpc_legacy_perf_current(user);
	ctx->nscalars = nscalars;
	ctx->nbufs = REMOTE_SCALARS_INBUFS(sc) +
		     REMOTE_SCALARS_OUTBUFS(sc);

	if (nscalars) {
		if (nscalars <= FASTRPC_STACK_ARGS) {
			ctx->maps = ctx->inline_maps;
			ctx->olaps = ctx->inline_olaps;
		} else {
			size_t maps_sz = nscalars * sizeof(*ctx->maps);
			size_t olaps_off = ALIGN(maps_sz, __alignof__(*ctx->olaps));
			size_t total = olaps_off + ctx->nbufs * sizeof(*ctx->olaps);

			ctx->maps = kzalloc(total, GFP_KERNEL);
			if (!ctx->maps) {
				kmem_cache_free(fastrpc_ctx_cache, ctx);
				return ERR_PTR(-ENOMEM);
			}
			if (ctx->nbufs)
				ctx->olaps = (struct fastrpc_buf_overlap *)((u8 *)ctx->maps + olaps_off);
		}
		ctx->args = args;
	}

	/* Released in fastrpc_context_put() */
	fastrpc_channel_ctx_get(cctx);
	/* Take a reference to user, released in fastrpc_context_free() */
	fastrpc_user_get(user);

	ctx->sc = sc;
	ctx->retval = -1;
	ctx->cctx = cctx;
	init_completion(&ctx->work);
	INIT_WORK(&ctx->put_work, fastrpc_context_put_wq);
	kref_init(&ctx->refcount);

	spin_lock_irqsave(&cctx->lock, flags);
	slot = find_next_zero_bit(cctx->ctx_bitmap, FASTRPC_CTX_MAX,
				  cctx->ctx_cursor);
	if (slot >= FASTRPC_CTX_MAX)
		slot = find_first_zero_bit(cctx->ctx_bitmap, FASTRPC_CTX_MAX);
	if (slot >= FASTRPC_CTX_MAX) {
		spin_unlock_irqrestore(&cctx->lock, flags);
		goto err_slot;
	}
	set_bit(slot, cctx->ctx_bitmap);
	cctx->ctx_table[slot] = ctx;
	cctx->ctx_cursor = (slot + 1) % FASTRPC_CTX_MAX;
	seq = (++cctx->ctx_seq) & FIELD_MAX(FASTRPC_CTXID_SEQ_MASK);
	if (!seq)
		seq = (++cctx->ctx_seq) & FIELD_MAX(FASTRPC_CTXID_SEQ_MASK);
	ctx->ctxid = FIELD_PREP(FASTRPC_CTXID_SEQ_MASK, seq) |
		     FIELD_PREP(FASTRPC_CTXID_MASK, slot) | (pd & 0xff);
	spin_unlock_irqrestore(&cctx->lock, flags);

	return ctx;
err_slot:
	fastrpc_user_put(user);
	fastrpc_channel_ctx_put(cctx);
	if (ctx->maps && ctx->maps != ctx->inline_maps)
		kfree(ctx->maps);
	kmem_cache_free(fastrpc_ctx_cache, ctx);

	return ERR_PTR(-ENOSPC);
}

static struct sg_table *
fastrpc_map_dma_buf(struct dma_buf_attachment *attachment,
		    enum dma_data_direction dir)
{
	struct fastrpc_dma_buf_attachment *a = attachment->priv;
	struct sg_table *table;
	int ret;

	table = &a->sgt;

	ret = dma_map_sgtable(attachment->dev, table, dir, 0);
	if (ret)
		table = ERR_PTR(ret);
	return table;
}

static void fastrpc_unmap_dma_buf(struct dma_buf_attachment *attach,
				  struct sg_table *table,
				  enum dma_data_direction dir)
{
	dma_unmap_sgtable(attach->dev, table, dir, 0);
}

static void fastrpc_release(struct dma_buf *dmabuf)
{
	struct fastrpc_buf *buffer = dmabuf->priv;

	fastrpc_buf_free(buffer);
}

static int fastrpc_dma_buf_attach(struct dma_buf *dmabuf,
				  struct dma_buf_attachment *attachment)
{
	struct fastrpc_dma_buf_attachment *a;
	struct fastrpc_buf *buffer = dmabuf->priv;
	int ret;

	a = kzalloc_obj(*a);
	if (!a)
		return -ENOMEM;

	ret = dma_get_sgtable(buffer->dev, &a->sgt, buffer->virt,
			      fastrpc_ipa_to_dma_addr(buffer->fl->cctx, buffer->dma_addr),
			      buffer->size);
	if (ret < 0) {
		dev_err_ratelimited(buffer->dev, "failed to get scatterlist from DMA API\n");
		kfree(a);
		return -EINVAL;
	}

	a->dev = attachment->dev;
	INIT_LIST_HEAD(&a->node);
	attachment->priv = a;

	mutex_lock(&buffer->lock);
	list_add(&a->node, &buffer->attachments);
	mutex_unlock(&buffer->lock);

	return 0;
}

static void fastrpc_dma_buf_detatch(struct dma_buf *dmabuf,
				    struct dma_buf_attachment *attachment)
{
	struct fastrpc_dma_buf_attachment *a = attachment->priv;
	struct fastrpc_buf *buffer = dmabuf->priv;

	mutex_lock(&buffer->lock);
	list_del(&a->node);
	mutex_unlock(&buffer->lock);
	sg_free_table(&a->sgt);
	kfree(a);
}

static int fastrpc_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct fastrpc_buf *buf = dmabuf->priv;

	iosys_map_set_vaddr(map, buf->virt);

	return 0;
}

static int fastrpc_mmap(struct dma_buf *dmabuf,
			struct vm_area_struct *vma)
{
	struct fastrpc_buf *buf = dmabuf->priv;
	size_t size = vma->vm_end - vma->vm_start;

	dma_resv_assert_held(dmabuf->resv);

	return dma_mmap_coherent(buf->dev, vma, buf->virt,
				 fastrpc_ipa_to_dma_addr(buf->fl->cctx, buf->dma_addr), size);
}

static const struct dma_buf_ops fastrpc_dma_buf_ops = {
	.attach = fastrpc_dma_buf_attach,
	.detach = fastrpc_dma_buf_detatch,
	.map_dma_buf = fastrpc_map_dma_buf,
	.unmap_dma_buf = fastrpc_unmap_dma_buf,
	.mmap = fastrpc_mmap,
	.vmap = fastrpc_vmap,
	.release = fastrpc_release,
};

static dma_addr_t fastrpc_compute_dma_addr(struct fastrpc_user *fl, dma_addr_t sg_dma_addr)
{
	return sg_dma_addr + fastrpc_sid_offset(fl->cctx, fl->sctx);
}

static int fastrpc_map_attach(struct fastrpc_user *fl, int fd, u64 len, u32 attr,
			      bool is_handle, struct fastrpc_map **ppmap)
{
	struct fastrpc_session_ctx *sess = fl->sctx;
	struct fastrpc_map *map = NULL;
	struct sg_table *table;
	struct scatterlist *sgl = NULL;
	int err = 0, sgl_index = 0;

	map = kzalloc_obj(*map);
	if (!map)
		return -ENOMEM;

	INIT_LIST_HEAD(&map->node);
	INIT_HLIST_NODE(&map->fd_node);
	kref_init(&map->refcount);

	map->fl = fl;
	map->fd = fd;
	map->is_handle = is_handle;
	map->buf = dma_buf_get(fd);
	if (IS_ERR(map->buf)) {
		err = PTR_ERR(map->buf);
		goto get_err;
	}

	/*
	 * The CDSP carveout is already assigned to the DSP. Retain the
	 * exporter reference until the DSP releases the handle, without
	 * creating a CPU mapping or adding a session ID to the address.
	 */
	if (fl->legacy && is_handle && (attr & FASTRPC_LEGACY_ATTR_NOMAP)) {
		phys_addr_t addr;
		size_t size;

		err = ion_cdsp_get_phys(map->buf, &addr, &size);
		if (err)
			goto attach_err;
		map->dma_addr = addr;
		map->size = size;
		map->len = len;
		goto publish;
	}

	map->attach = dma_buf_attach(map->buf, sess->dev);
	if (IS_ERR(map->attach)) {
		dev_dbg(sess->dev, "Failed to attach dmabuf\n");
		err = PTR_ERR(map->attach);
		goto attach_err;
	}

	table = dma_buf_map_attachment_unlocked(map->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(table)) {
		err = PTR_ERR(table);
		goto map_err;
	}
	map->table = table;

	if (!(attr & FASTRPC_ATTR_SECUREMAP) &&
	    !fastrpc_valid_iova(fl, sg_dma_address(table->sgl))) {
		err = -ERANGE;
		goto unmap_err;
	}
	if (attr & FASTRPC_ATTR_SECUREMAP)
		map->dma_addr = sg_phys(map->table->sgl);
	else
		map->dma_addr = fastrpc_compute_dma_addr(fl, sg_dma_address(map->table->sgl));
	for_each_sg(map->table->sgl, sgl, map->table->nents, sgl_index) {
		if (fl->legacy && sg_dma_address(sgl) != sg_dma_address(table->sgl) + map->size) {
			err = -EINVAL;
			goto unmap_err;
		}
		map->size += sg_dma_len(sgl);
	}
	if (len > map->size) {
		dev_dbg(sess->dev, "Bad size passed len 0x%llx map size 0x%llx\n",
				len, map->size);
		err = -EINVAL;
		goto unmap_err;
	}
	map->va = sg_virt(map->table->sgl);
	map->len = len;

	if (attr & FASTRPC_ATTR_SECUREMAP) {
		/*
		 * If subsystem VMIDs are defined in DTSI, then do
		 * hyp_assign from HLOS to those VM(s)
		 */
		u64 src_perms = BIT(QCOM_SCM_VMID_HLOS);
		struct qcom_scm_vmperm dst_perms[2] = {0};

		dst_perms[0].vmid = QCOM_SCM_VMID_HLOS;
		dst_perms[0].perm = QCOM_SCM_PERM_RW;
		dst_perms[1].vmid = fl->cctx->vmperms[0].vmid;
		dst_perms[1].perm = QCOM_SCM_PERM_RWX;
		err = qcom_scm_assign_mem(map->dma_addr, (u64)map->len, &src_perms, dst_perms, 2);
		if (err) {
			dev_err_ratelimited(sess->dev,
				"Failed to assign memory with dma_addr %pad size 0x%llx err %d\n",
				&map->dma_addr, map->len, err);
			goto unmap_err;
		}
	}
publish:
	map->attr = attr;
	spin_lock(&fl->lock);
	list_add_tail(&map->node, &fl->maps);
	hash_add(fl->map_hash, &map->fd_node, map->fd);
	spin_unlock(&fl->lock);
	*ppmap = map;

	return 0;

unmap_err:
	dma_buf_unmap_attachment_unlocked(map->attach, map->table,
					  DMA_BIDIRECTIONAL);
map_err:
	dma_buf_detach(map->buf, map->attach);
attach_err:
	dma_buf_put(map->buf);
get_err:
	kfree(map);

	return err;
}

static int fastrpc_map_create(struct fastrpc_user *fl, int fd,
			      u64 len, u32 attr, struct fastrpc_map **ppmap)
{
	if (!fastrpc_map_lookup(fl, fd, ppmap, true))
		return 0;

	return fastrpc_map_attach(fl, fd, len, attr, false, ppmap);
}

/*
 * Fastrpc payload buffer with metadata looks like:
 *
 * >>>>>>  START of METADATA <<<<<<<<<
 * +---------------------------------+
 * |           Arguments             |
 * | type:(union fastrpc_remote_arg)|
 * |             (0 - N)             |
 * +---------------------------------+
 * |         Invoke Buffer list      |
 * | type:(struct fastrpc_invoke_buf)|
 * |           (0 - N)               |
 * +---------------------------------+
 * |         Page info list          |
 * | type:(struct fastrpc_phy_page)  |
 * |             (0 - N)             |
 * +---------------------------------+
 * |         Optional info           |
 * |(can be specific to SoC/Firmware)|
 * +---------------------------------+
 * >>>>>>>>  END of METADATA <<<<<<<<<
 * +---------------------------------+
 * |         Inline ARGS             |
 * |            (0-N)                |
 * +---------------------------------+
 */

static int fastrpc_get_meta_size(struct fastrpc_invoke_ctx *ctx)
{
	int size = 0;

	size = (sizeof(struct fastrpc_remote_buf) +
		sizeof(struct fastrpc_invoke_buf) +
		sizeof(struct fastrpc_phy_page)) * ctx->nscalars +
		sizeof(u64) * FASTRPC_MAX_FDLIST +
		sizeof(u32) * FASTRPC_MAX_CRCLIST;
	if (!ctx->fl->legacy)
		size += sizeof(u32);

	return size;
}

static u64 fastrpc_get_payload_size(struct fastrpc_invoke_ctx *ctx, int metalen)
{
	u64 size = metalen;
	int oix;

	for (oix = 0; oix < ctx->nbufs; oix++) {
		int i = ctx->olaps[oix].raix;

		if (ctx->maps[i] || !ctx->args[i].length)
			continue;
		if (size > SIZE_MAX - FASTRPC_ALIGN)
			return U64_MAX;
		if (!ctx->olaps[oix].offset)
			size = ALIGN(size, FASTRPC_ALIGN);
		if (check_add_overflow(size, ctx->olaps[oix].mend - ctx->olaps[oix].mstart, &size))
			return U64_MAX;
	}

	return size;
}

static int fastrpc_create_maps(struct fastrpc_invoke_ctx *ctx)
{
	struct fastrpc_user *fl = ctx->fl;
	int i, err;

	for (i = 0; i < ctx->nscalars; ++i) {
		const struct fastrpc_invoke_args *arg = &ctx->args[i];
		bool handle = i >= ctx->nbufs;
		u32 attr = fl->legacy ? 0 : arg->attr;

		if (arg->fd == -1 || (!arg->fd && !fl->legacy) ||
		    (!arg->length && !(fl->legacy && handle)))
			continue;

		if (fl->legacy && handle && (arg->attr & FASTRPC_LEGACY_ATTR_NOMAP)) {
			if (!fl->cdsp_nomap_allowed)
				return -EACCES;
			attr = FASTRPC_LEGACY_ATTR_NOMAP;
		}

		if (handle)
			err = fastrpc_map_attach(fl, arg->fd, arg->length, attr, true,
						 &ctx->maps[i]);
		else
			err = fastrpc_map_create(fl, arg->fd, arg->length, attr, &ctx->maps[i]);
		if (err) {
			dev_dbg(fl->sctx->dev, "Error Creating map %d\n", err);
			return -EINVAL;
		}

	}
	return 0;
}

static struct fastrpc_invoke_buf *fastrpc_invoke_buf_start(union fastrpc_remote_arg *pra, int len)
{
	return (struct fastrpc_invoke_buf *)(&pra[len]);
}

static struct fastrpc_phy_page *fastrpc_phy_page_start(struct fastrpc_invoke_buf *buf, int len)
{
	return (struct fastrpc_phy_page *)(&buf[len]);
}

static int fastrpc_get_mapped_page(struct fastrpc_invoke_ctx *ctx, int i,
				    struct fastrpc_phy_page *page)
{
	const struct fastrpc_invoke_args *arg = &ctx->args[i];
	struct fastrpc_map *map = ctx->maps[i];
	bool legacy = ctx->fl->legacy;
	struct vm_area_struct *vma;
	u64 end, offset = 0;
	int err = 0;

	if (arg->length > map->size || check_add_overflow(arg->ptr, arg->length - 1, &end))
		return -EINVAL;
	if (!legacy || !(arg->attr & FASTRPC_LEGACY_ATTR_NOVA)) {
#ifndef MODULE
		vma = lock_vma_under_rcu(current->mm, arg->ptr);
		if (vma) {
			if (legacy && (vma->vm_file != map->buf->file || end >= vma->vm_end))
				err = -EFAULT;
			else
				offset = (arg->ptr & PAGE_MASK) - vma->vm_start +
					 ((u64)vma->vm_pgoff << PAGE_SHIFT);
			vma_end_read(vma);
		} else
#endif
		{
			mmap_read_lock(current->mm);
			vma = vma_lookup(current->mm, arg->ptr);
			if (legacy && (!vma || vma->vm_file != map->buf->file || end >= vma->vm_end))
				err = -EFAULT;
			else if (vma)
				offset = (arg->ptr & PAGE_MASK) - vma->vm_start +
					 ((u64)vma->vm_pgoff << PAGE_SHIFT);
			mmap_read_unlock(current->mm);
		}
		if (err)
			return err;
	}

	page->size = (end & PAGE_MASK) - (arg->ptr & PAGE_MASK) + PAGE_SIZE;
	if (offset > map->size || page->size > map->size - offset)
		return -EINVAL;
	page->addr = map->dma_addr + offset;
	if (legacy && (arg->attr & FASTRPC_LEGACY_ATTR_NON_COHERENT) &&
	    !(arg->attr & FASTRPC_LEGACY_ATTR_COHERENT)) {
		u64 start = fastrpc_perf_start(ctx);

		err = dma_buf_end_cpu_access(map->buf, DMA_BIDIRECTIONAL);
		fastrpc_perf_add(ctx, FASTRPC_PERF_FLUSH, start);
	}
	return err;
}

static int fastrpc_get_args(u32 kernel, struct fastrpc_invoke_ctx *ctx)
{
	struct device *dev = ctx->fl->sctx->dev;
	union fastrpc_remote_arg *rpra;
	struct fastrpc_invoke_buf *list;
	struct fastrpc_phy_page *pages;
	int inbufs, i, oix, err = 0;
	u64 len, rlen, pkt_size;
	u64 pg_start, pg_end;
	u64 start;
	uintptr_t args;
	bool reused = false;
	int metalen;

	if (ctx->fl->legacy && !ctx->nscalars)
		return 0;

	inbufs = REMOTE_SCALARS_INBUFS(ctx->sc);
	metalen = fastrpc_get_meta_size(ctx);

	start = fastrpc_perf_start(ctx);
	err = fastrpc_create_maps(ctx);
	fastrpc_perf_add(ctx, FASTRPC_PERF_MAP, start);
	if (err)
		return err;
	err = fastrpc_get_buff_overlaps(ctx, kernel);
	if (err)
		return err;
	pkt_size = fastrpc_get_payload_size(ctx, metalen);
	if (pkt_size > SIZE_MAX - PAGE_SIZE)
		return -EOVERFLOW;

	ctx->msg_sz = pkt_size;

	err = fastrpc_payload_buf_get(ctx, pkt_size, &reused);
	if (err)
		return err;

	if (reused)
		memset(ctx->buf->virt, 0, metalen);

	rpra = ctx->buf->virt;
	list = fastrpc_invoke_buf_start(rpra, ctx->nscalars);
	pages = fastrpc_phy_page_start(list, ctx->nscalars);
	ctx->fdlist = (u64 *)(pages + ctx->nscalars);
	ctx->crc = (u32 *)(ctx->fdlist + FASTRPC_MAX_FDLIST);

	args = (uintptr_t)ctx->buf->virt + metalen;
	rlen = pkt_size - metalen;

	for (oix = 0; oix < ctx->nbufs; ++oix) {
		u64 mlen;

		i = ctx->olaps[oix].raix;
		len = ctx->args[i].length;

		rpra[i].buf.pv = 0;
		rpra[i].buf.len = len;
		list[i].num = len ? 1 : 0;
		list[i].pgidx = i;

		if (!len)
			continue;

		if (ctx->maps[i]) {
			rpra[i].buf.pv = (u64) ctx->args[i].ptr;
			start = fastrpc_perf_start(ctx);
			err = fastrpc_get_mapped_page(ctx, i, &pages[i]);
			fastrpc_perf_add(ctx, FASTRPC_PERF_MAP, start);
			if (err)
				goto bail;
		} else {
			void *tail;

			if (ctx->olaps[oix].offset == 0) {
				uintptr_t aligned = ALIGN(args, FASTRPC_ALIGN);

				if (reused && aligned > args)
					memset((void *)args, 0, aligned - args);
				rlen -= aligned - args;
				args = aligned;
			}

			mlen = ctx->olaps[oix].mend - ctx->olaps[oix].mstart;
			tail = (void *)args;

			rpra[i].buf.pv = args - ctx->olaps[oix].offset;
			ctx->olaps[oix].payload_offset = rpra[i].buf.pv - (uintptr_t)ctx->buf->virt;
			if (rlen < mlen || len > pkt_size ||
			    ctx->olaps[oix].payload_offset > pkt_size - len) {
				err = -EINVAL;
				goto bail;
			}
			pages[i].addr = ctx->buf->dma_addr -
					ctx->olaps[oix].offset +
					(pkt_size - rlen);
			pages[i].addr = pages[i].addr &	PAGE_MASK;

			pg_start = (rpra[i].buf.pv & PAGE_MASK) >> PAGE_SHIFT;
			pg_end = ((rpra[i].buf.pv + len - 1) & PAGE_MASK) >> PAGE_SHIFT;
			pages[i].size = (pg_end - pg_start + 1) * PAGE_SIZE;
			args = args + mlen;
			rlen -= mlen;

			if (i < inbufs) {
				void *dst = (void *)(uintptr_t)rpra[i].buf.pv;
				void *src = (void *)(uintptr_t)ctx->args[i].ptr;

				start = fastrpc_perf_start(ctx);
				if (!kernel) {
					if (copy_from_user(dst, (void __user *)src,
							   len)) {
						err = -EFAULT;
						goto bail;
					}
				} else {
					memcpy(dst, src, len);
				}
				fastrpc_perf_add(ctx, FASTRPC_PERF_COPY, start);
			} else if (reused && mlen) {
				memset(tail, 0, mlen);
			}
		}
	}

	for (i = ctx->nbufs; i < ctx->nscalars; ++i) {
		list[i].num = ctx->args[i].length ? 1 : 0;
		list[i].pgidx = i;
		if (ctx->maps[i]) {
			pages[i].addr = ctx->maps[i]->dma_addr;
			pages[i].size = ctx->maps[i]->size;
			if (ctx->fl->legacy && (ctx->args[i].ptr > pages[i].size ||
			    ctx->args[i].length > pages[i].size - ctx->args[i].ptr)) {
				err = -EINVAL;
				goto bail;
			}
			/* NOMAP carries the length in dma.len only on the wire. */
			if (ctx->fl->legacy && (ctx->maps[i]->attr & FASTRPC_LEGACY_ATTR_NOMAP))
				pages[i].size = 0;
		}
		rpra[i].dma.fd = ctx->args[i].fd;
		rpra[i].dma.len = ctx->args[i].length;
		rpra[i].dma.offset = (u64) ctx->args[i].ptr;
	}

bail:
	if (err)
		dev_dbg(dev, "Error: get invoke args failed:%d\n", err);

	return err;
}

static int fastrpc_put_args(struct fastrpc_invoke_ctx *ctx, u32 kernel, u32 __user *crc)
{
	struct fastrpc_user *fl = ctx->fl;
	int oix, inbufs;
	int ret = 0;

	if (!ctx->buf)
		return 0;

	inbufs = REMOTE_SCALARS_INBUFS(ctx->sc);

	for (oix = 0; oix < ctx->nbufs; ++oix) {
		const struct fastrpc_buf_overlap *olap = &ctx->olaps[oix];
		const struct fastrpc_invoke_args *arg = &ctx->args[olap->raix];
		struct fastrpc_map *map = ctx->maps[olap->raix];
		void *src = ctx->buf->virt + olap->payload_offset;
		void *dst = (void *)(uintptr_t)arg->ptr;

		if (olap->raix < inbufs || !arg->length)
			continue;
		if (map) {
			if (fl->legacy && (arg->attr & FASTRPC_LEGACY_ATTR_NON_COHERENT) &&
			    !(arg->attr & FASTRPC_LEGACY_ATTR_COHERENT)) {
				u64 start = fastrpc_perf_start(ctx);

				ret = dma_buf_begin_cpu_access(map->buf, DMA_FROM_DEVICE);
				fastrpc_perf_add(ctx, FASTRPC_PERF_INVALIDATE, start);
			}
		} else if (kernel) {
			memcpy(dst, src, arg->length);
		} else if (copy_to_user((void __user *)dst, src, arg->length)) {
			ret = -EFAULT;
		}
		if (ret)
			break;
	}

	if (fl->legacy && !ret && crc &&
	    copy_to_user(crc, ctx->crc, sizeof(*crc) * FASTRPC_MAX_CRCLIST))
		ret = -EFAULT;

	return ret;
}

static bool fastrpc_legacy_stay_awake(struct fastrpc_user *fl)
{
	unsigned long flags;
	bool enabled;

	if (!READ_ONCE(fl->wake_enabled))
		return false;

	spin_lock_irqsave(&fl->wake_lock, flags);
	enabled = fl->wake_enabled;
	if (enabled && !fl->wake_users++)
		__pm_stay_awake(fl->wake_source);
	spin_unlock_irqrestore(&fl->wake_lock, flags);
	return enabled;
}

static void fastrpc_legacy_relax(struct fastrpc_user *fl, bool awake)
{
	unsigned long flags;

	if (!awake)
		return;

	spin_lock_irqsave(&fl->wake_lock, flags);
	if (!--fl->wake_users)
		__pm_relax(fl->wake_source);
	spin_unlock_irqrestore(&fl->wake_lock, flags);
}

static void fastrpc_complete_invoke(struct fastrpc_invoke_ctx *ctx, int retval)
{
	lockdep_assert_held(&ctx->cctx->lock);

	if (!ctx->response_pending)
		return;

	ctx->response_pending = false;
	fastrpc_ctx_retire_locked(ctx);
	ctx->retval = retval;
	if (ctx->interrupted) {
		complete(&ctx->work);
		/* DMA buffers must be released in process context. */
		queue_work(fastrpc_workqueue, &ctx->put_work);
	} else {
		ctx->wake_held = fastrpc_legacy_stay_awake(ctx->fl);
		ctx->response_done = true;
		complete(&ctx->work);
	}
}

static int fastrpc_invoke_send(struct fastrpc_invoke_ctx *ctx, u32 kernel, u32 handle)
{
	struct fastrpc_channel_ctx *cctx = ctx->cctx;
	struct fastrpc_user *fl = ctx->fl;
	struct fastrpc_msg *msg = &ctx->msg;
	struct rpmsg_device *rpdev;
	unsigned long flags;
	int i, idx, ret;

	msg->client_id = fl->client_id;
	msg->tid = current->pid | (fl->client_id & FASTRPC_LEGACY_SESSION_BIT);

	if (kernel)
		msg->client_id = 0;

	msg->ctx = ctx->ctxid;
	msg->handle = handle;
	msg->sc = ctx->sc;
	msg->addr = ctx->buf ? ctx->buf->dma_addr : 0;
	msg->size = roundup(ctx->msg_sz, PAGE_SIZE);

	idx = srcu_read_lock(&cctx->rpmsg_srcu);
	rpdev = READ_ONCE(cctx->rpdev);
	if (!rpdev) {
		ret = -EPIPE;
		goto unlock;
	}
	spin_lock_irqsave(&cctx->lock, flags);
	fastrpc_context_get(ctx);
	ctx->response_pending = true;
	spin_unlock_irqrestore(&cctx->lock, flags);
	if (ctx->nscalars > ctx->nbufs) {
		spin_lock(&fl->lock);
		for (i = ctx->nbufs; i < ctx->nscalars; i++) {
			if (ctx->maps[i]) {
				kref_get(&ctx->maps[i]->refcount);
				ctx->maps[i]->dsp_owned = true;
			}
		}
		spin_unlock(&fl->lock);
	}
	ret = rpmsg_send(rpdev->ept, (void *)msg, sizeof(*msg));
	ctx->sent = !ret;
	if (fl->legacy && ctx->sent) {
		spin_lock(&fl->lock);
		for (i = 0; i < ctx->nbufs; i++) {
			struct fastrpc_map *map = ctx->maps[i];

			if (map && !map->keep_map &&
			    (ctx->args[i].attr & FASTRPC_LEGACY_ATTR_KEEP_MAP)) {
				kref_get(&map->refcount);
				map->keep_map = true;
			}
		}
		spin_unlock(&fl->lock);
	}
	if (ret) {
		spin_lock_irqsave(&cctx->lock, flags);
		fastrpc_complete_invoke(ctx, ret);
		spin_unlock_irqrestore(&cctx->lock, flags);
	}

unlock:
	srcu_read_unlock(&cctx->rpmsg_srcu, idx);
	return ret;
}

static inline int fastrpc_wait_for_response(struct fastrpc_invoke_ctx *ctx,
					    u32 kernel)
{
	int err = 0;

	if (kernel) {
		if (!wait_for_completion_timeout(&ctx->work, 10 * HZ))
			err = -ETIMEDOUT;
	} else {
		/*
		 * Keep a sleeping listener on its original RPC across suspend.
		 * Restarting the ioctl would queue a second request while the
		 * DSP still owns the first one.
		 */
		err = wait_for_completion_state(&ctx->work,
						TASK_INTERRUPTIBLE | TASK_FREEZABLE);
	}

	return err;
}

static int fastrpc_do_invoke(struct fastrpc_user *fl, u32 kernel, u32 handle, u32 sc, int pd,
			     const struct fastrpc_invoke_args *args, u32 __user *crc)
{
	struct fastrpc_invoke_ctx *ctx = NULL;
	bool awake, wake_held, drop_completion_ref = false;
	unsigned long flags;
	u64 started, stage;
	int err = 0;

	if (!fl->sctx)
		return -EINVAL;

	if (!READ_ONCE(fl->cctx->rpdev))
		return -EPIPE;

	if (!kernel && (handle == FASTRPC_INIT_HANDLE ||
			    (fl->legacy && handle == FASTRPC_DSP_UTILITIES_HANDLE))) {
		dev_warn_ratelimited(fl->sctx->dev, "user app trying to send a kernel RPC message (%d)\n",  handle);
		return -EPERM;
	}

	ctx = fastrpc_context_alloc(fl, sc, pd, args);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	started = fastrpc_perf_start(ctx);
	awake = fastrpc_legacy_stay_awake(fl);
	stage = fastrpc_perf_start(ctx);
	err = fastrpc_get_args(kernel, ctx);
	fastrpc_perf_add(ctx, FASTRPC_PERF_GET_ARGS, stage);
	if (err)
		goto bail;

	/* make sure that all CPU memory writes are seen by DSP */
	dma_wmb();
	/* Send invoke buffer to remote dsp */
	stage = fastrpc_perf_start(ctx);
	err = fastrpc_invoke_send(ctx, kernel, handle);
	fastrpc_perf_add(ctx, FASTRPC_PERF_RPMSG, stage);
	fastrpc_legacy_relax(fl, awake);
	awake = false;
	if (err)
		goto bail;

	err = fastrpc_wait_for_response(ctx, kernel);
	if (err)
		goto bail;
	if (ctx->retval == -EPIPE) {
		err = -EPIPE;
		goto bail;
	}

	/* make sure that all memory writes by DSP are seen by CPU */
	dma_rmb();
	/* populate all the output buffers with results */
	stage = fastrpc_perf_start(ctx);
	err = fastrpc_put_args(ctx, kernel, crc);
	fastrpc_perf_add(ctx, FASTRPC_PERF_PUT_ARGS, stage);
	if (err)
		goto bail;

	/* Check the response from remote dsp */
	err = ctx->retval;
	if (err)
		goto bail;

bail:
	fastrpc_legacy_relax(fl, awake);
	if (ctx->perf && err != -ERESTARTSYS) {
		if (handle != FASTRPC_DSP_LISTENER_HANDLE)
			fastrpc_perf_add(ctx, FASTRPC_PERF_INVOKE, started);
		if (handle > FASTRPC_MAX_STATIC_HANDLE)
			atomic64_inc(&ctx->perf->values[FASTRPC_PERF_COUNT]);
	}
	spin_lock_irqsave(&fl->cctx->lock, flags);
	if (ctx->response_pending) {
		ctx->interrupted = true;
	} else if (ctx->response_done) {
		ctx->response_done = false;
		drop_completion_ref = true;
	} else {
		fastrpc_ctx_retire_locked(ctx);
	}
	wake_held = ctx->wake_held;
	ctx->wake_held = false;
	spin_unlock_irqrestore(&fl->cctx->lock, flags);
	fastrpc_legacy_relax(fl, wake_held);
	if (drop_completion_ref)
		fastrpc_context_put(ctx);
	fastrpc_context_put(ctx);

	if (err)
		dev_dbg(fl->sctx->dev, "Error: Invoke Failed %d\n", err);

	return err;
}

static int fastrpc_internal_invoke(struct fastrpc_user *fl, u32 kernel, u32 handle, u32 sc,
				   const struct fastrpc_invoke_args *args)
{
	return fastrpc_do_invoke(fl, kernel, handle, sc, fl->pd, args, NULL);
}

static bool is_session_rejected(struct fastrpc_user *fl, bool unsigned_pd_request)
{
	/* Check if the device node is non-secure and channel is secure*/
	if (!fl->is_secure_dev && fl->cctx->secure) {
		/*
		 * Allow untrusted applications to offload only to Unsigned PD when
		 * channel is configured as secure and block untrusted apps on channel
		 * that does not support unsigned PD offload
		 */
		if (!fl->cctx->unsigned_support || !unsigned_pd_request) {
			dev_err_ratelimited(fl->cctx->dev,
					    "Error: Untrusted application trying to offload to signed PD\n");
			return true;
		}
	}

	return false;
}

static int fastrpc_create_static_process(struct fastrpc_user *fl,
					 const struct fastrpc_init_create_static *init)
{
	struct fastrpc_invoke_args args[FASTRPC_CREATE_STATIC_PROCESS_NARGS];
	struct fastrpc_phy_page page = {};
	struct fastrpc_channel_ctx *cctx = fl->cctx;
	char *name;
	int err;
	struct {
		int client_id;
		u32 namelen;
		u32 pageslen;
	} inbuf;
	u32 sc;

	if (!cctx->remote_heap_addr || !cctx->remote_heap_size) {
		err = -ENOMEM;
		dev_err_ratelimited(fl->sctx->dev,
				    "remote heap memory region is not added\n");
		return err;
	}

	if (init->namelen > INIT_FILE_NAMELEN_MAX ||
	    (fl->legacy && (!init->namelen || init->memlen > cctx->remote_heap_size)))
		return -EINVAL;

	name = memdup_user(u64_to_user_ptr(init->name), init->namelen);
	if (IS_ERR(name))
		return PTR_ERR(name);
	if (fl->legacy && name[init->namelen - 1]) {
		kfree(name);
		return -EINVAL;
	}
	inbuf.client_id = fl->client_id;
	inbuf.namelen = init->namelen;
	inbuf.pageslen = 0;

	fl->pd = USER_PD;

	args[0] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)&inbuf, .length = sizeof(inbuf), .fd = -1,
	};
	args[1] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)name, .length = inbuf.namelen, .fd = -1,
	};
	args[2] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)&page, .length = sizeof(page), .fd = -1,
	};

	/*
	 * Audio PD is a static PD and retains the remote heap
	 * information across daemon restarts. Therefore only
	 * the first attach should provide heap information to
	 * DSP. Subsequent attaches reuse the previously
	 * initialized memory pool.
	 */
	mutex_lock(&cctx->audio_lock);
	if (!cctx->audio_init_mem) {
		page.addr = cctx->remote_heap_addr;
		page.size = cctx->remote_heap_size;
		inbuf.pageslen = 1;
	}

	sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_CREATE_STATIC, 3, 0);

	err = fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE,
				      sc, args);
	if (!err)
		cctx->audio_init_mem = true;
	mutex_unlock(&cctx->audio_lock);
	kfree(name);

	return err;
}

static int fastrpc_init_create_static_process(struct fastrpc_user *fl, void __user *argp)
{
	struct fastrpc_init_create_static init;

	if (copy_from_user(&init, argp, sizeof(init)))
		return -EFAULT;
	return fastrpc_create_static_process(fl, &init);
}

static int fastrpc_create_process(struct fastrpc_user *fl, const struct fastrpc_init_create *init)
{
	struct fastrpc_invoke_args args[FASTRPC_CREATE_PROCESS_NARGS];
	struct fastrpc_phy_page pages[1];
	struct fastrpc_map *map = NULL;
	struct fastrpc_buf *imem = NULL;
	int memlen;
	int err;
	struct {
		int client_id;
		u32 namelen;
		u32 filelen;
		u32 pageslen;
		u32 attrs;
		u32 siglen;
	} inbuf;
	u32 sc;
	bool unsigned_module = init->attrs & FASTRPC_MODE_UNSIGNED_MODULE;

	if (is_session_rejected(fl, unsigned_module))
		return -ECONNREFUSED;
	if (init->filelen > INIT_FILELEN_MAX)
		return -EINVAL;

	inbuf.client_id = fl->client_id;
	inbuf.namelen = strlen(current->comm) + 1;
	inbuf.filelen = init->filelen;
	inbuf.pageslen = 1;
	inbuf.attrs = init->attrs;
	inbuf.siglen = init->siglen;
	fl->pd = USER_PD;

	if (!fl->legacy && init->filelen && init->filefd) {
		err = fastrpc_map_create(fl, init->filefd, init->filelen, 0, &map);
		if (err)
			return err;
	}

	memlen = fl->legacy ? 3 * SZ_1M : INIT_FILELEN_MAX;
	memlen = ALIGN(max(memlen, (int)init->filelen * 4), SZ_1M);
	err = fastrpc_buf_alloc(fl, fl->sctx->dev, memlen,
				&imem);
	if (err)
		goto err_alloc;

	fl->init_mem = imem;
	pages[0].addr = imem->dma_addr;
	pages[0].size = imem->size;

	args[0] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)&inbuf, .length = sizeof(inbuf), .fd = -1,
	};
	args[1] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)current->comm, .length = inbuf.namelen, .fd = -1,
	};
	args[2] = (struct fastrpc_invoke_args) {
		.ptr = init->file, .length = inbuf.filelen, .fd = init->filefd,
	};
	args[3] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)pages, .length = sizeof(pages), .fd = -1,
	};
	args[4] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)&inbuf.attrs, .length = sizeof(inbuf.attrs), .fd = -1,
	};
	args[5] = (struct fastrpc_invoke_args) {
		.ptr = (uintptr_t)&inbuf.siglen, .length = sizeof(inbuf.siglen), .fd = -1,
	};

	sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_CREATE, 4, 0);
	if (init->attrs)
		sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_CREATE_ATTR, fl->legacy ? 6 : 4, 0);

	err = fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE,
				      sc, args);
	if (!err || (fl->legacy && err == -ETIMEDOUT))
		return err;

	fl->init_mem = NULL;
	fastrpc_buf_free(imem);
err_alloc:
	fastrpc_map_put(map);

	return err;
}

static int fastrpc_init_create_process(struct fastrpc_user *fl, void __user *argp)
{
	struct fastrpc_init_create init;

	if (copy_from_user(&init, argp, sizeof(init)))
		return -EFAULT;
	return fastrpc_create_process(fl, &init);
}

static int fastrpc_user_bind(struct fastrpc_user *fl,
			     struct fastrpc_channel_ctx *cctx, int client_id)
{
	unsigned long flags;
	int err = -EBUSY;
	int i;

	spin_lock_irqsave(&cctx->lock, flags);
	if (!cctx->rpdev) {
		err = -ENOTCONN;
		goto unlock;
	}

	for (i = 0; i < cctx->sesscount; i++) {
		if (!cctx->session[i].used && cctx->session[i].valid) {
			cctx->session[i].used = true;
			fl->sctx = &cctx->session[i];
			fl->client_id = client_id ?: i + 1;
			fl->cctx = cctx;
			get_device(fl->sctx->dev);
			fastrpc_channel_ctx_get(cctx);
			err = 0;
			break;
		}
	}
unlock:
	spin_unlock_irqrestore(&cctx->lock, flags);

	return err;
}

static int fastrpc_release_current_dsp_process(struct fastrpc_user *fl)
{
	struct fastrpc_invoke_args args[1];
	int client_id = 0;
	u32 sc;

	client_id = fl->client_id;
	args[0].ptr = (u64)(uintptr_t) &client_id;
	args[0].length = sizeof(client_id);
	args[0].fd = -1;
	sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_RELEASE, 1, 0);

	return fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE,
				       sc, &args[0]);
}

static int fastrpc_device_release(struct inode *inode, struct file *file)
{
	struct fastrpc_user *fl = file->private_data;

	fastrpc_release_current_dsp_process(fl);
	file->private_data = NULL;
	fastrpc_user_put(fl);

	return 0;
}

static struct fastrpc_user *fastrpc_user_alloc(bool secure)
{
	struct fastrpc_user *fl;

	fl = kzalloc_obj(*fl);
	if (!fl)
		return NULL;

	spin_lock_init(&fl->lock);
	spin_lock_init(&fl->wake_lock);
	mutex_init(&fl->mutex);
	xa_init(&fl->perf);
	INIT_LIST_HEAD(&fl->maps);
	hash_init(fl->map_hash);
	INIT_LIST_HEAD(&fl->mmaps);
	fl->is_secure_dev = secure;
	kref_init(&fl->refcount);

	return fl;
}

static int fastrpc_device_open(struct inode *inode, struct file *filp)
{
	struct fastrpc_device *fdevice = miscdev_to_fdevice(filp->private_data);
	struct fastrpc_user *fl;
	int err;

	fl = fastrpc_user_alloc(fdevice->secure);
	if (!fl)
		return -ENOMEM;

	err = fastrpc_user_bind(fl, fdevice->cctx, 0);
	if (err) {
		fastrpc_user_put(fl);
		return err;
	}

	filp->private_data = fl;
	return 0;
}

static int fastrpc_dmabuf_alloc(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_alloc_dma_buf bp;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct fastrpc_buf *buf = NULL;
	int err;

	if (copy_from_user(&bp, argp, sizeof(bp)))
		return -EFAULT;

	err = fastrpc_buf_alloc(fl, fl->sctx->dev, bp.size, &buf);
	if (err)
		return err;
	exp_info.ops = &fastrpc_dma_buf_ops;
	exp_info.size = bp.size;
	exp_info.flags = O_RDWR;
	exp_info.priv = buf;
	buf->dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(buf->dmabuf)) {
		err = PTR_ERR(buf->dmabuf);
		fastrpc_buf_free(buf);
		return err;
	}

	bp.fd = get_unused_fd_flags(O_ACCMODE);
	if (bp.fd < 0) {
		dma_buf_put(buf->dmabuf);
		return bp.fd;
	}

	if (copy_to_user(argp, &bp, sizeof(bp))) {
		put_unused_fd(bp.fd);
		dma_buf_put(buf->dmabuf);
		return -EFAULT;
	}

	dma_buf_fd_install(buf->dmabuf, bp.fd);

	return 0;
}

static int fastrpc_init_attach(struct fastrpc_user *fl, int pd)
{
	struct fastrpc_invoke_args args[1];
	int client_id = fl->client_id;
	u32 sc;

	args[0].ptr = (u64)(uintptr_t) &client_id;
	args[0].length = sizeof(client_id);
	args[0].fd = -1;
	sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_ATTACH, 1, 0);
	fl->pd = pd;

	return fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE,
				       sc, &args[0]);
}

static int fastrpc_invoke(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_invoke_args stack_args[FASTRPC_STACK_ARGS];
	struct fastrpc_invoke_args *args = NULL;
	struct fastrpc_invoke inv;
	u32 nscalars;
	int err;

	if (copy_from_user(&inv, argp, sizeof(inv)))
		return -EFAULT;

	/* nscalars is truncated here to max supported value */
	nscalars = REMOTE_SCALARS_LENGTH(inv.sc);
	if (nscalars) {
		if (nscalars <= ARRAY_SIZE(stack_args)) {
			args = stack_args;
		} else {
			args = kzalloc_objs(*args, nscalars);
			if (!args)
				return -ENOMEM;
		}

		if (copy_from_user(args, (void __user *)(uintptr_t)inv.args,
				   nscalars * sizeof(*args))) {
			if (args != stack_args)
				kfree(args);
			return -EFAULT;
		}
	}

	err = fastrpc_internal_invoke(fl, false, inv.handle, inv.sc, args);
	if (args != stack_args)
		kfree(args);

	return err;
}

static int fastrpc_get_info_from_dsp(struct fastrpc_user *fl, uint32_t *dsp_attr_buf,
				     uint32_t dsp_attr_buf_len)
{
	struct fastrpc_invoke_args args[2] = { 0 };
	int pd = fl->legacy ? USER_PD : fl->pd;

	/*
	 * Capability filled in userspace. This carries the information
	 * about the remoteproc support which is fetched from the remoteproc
	 * sysfs node by userspace.
	 */
	dsp_attr_buf[0] = 0;
	dsp_attr_buf_len -= 1;

	args[0].ptr = (u64)(uintptr_t)&dsp_attr_buf_len;
	args[0].length = sizeof(dsp_attr_buf_len);
	args[0].fd = -1;
	args[1].ptr = (u64)(uintptr_t)&dsp_attr_buf[1];
	args[1].length = dsp_attr_buf_len * sizeof(u32);
	args[1].fd = -1;

	return fastrpc_do_invoke(fl, true, FASTRPC_DSP_UTILITIES_HANDLE,
				 FASTRPC_SCALARS(0, 1, 1), pd, args, NULL);
}

static int fastrpc_get_info_from_kernel(struct fastrpc_ioctl_capability *cap,
					struct fastrpc_user *fl)
{
	struct fastrpc_channel_ctx *cctx = fl->cctx;
	uint32_t attribute_id = cap->attribute_id;
	uint32_t *dsp_attributes;
	int err = 0;

	/* Lockless fast path once DSP attributes are cached */
	if (smp_load_acquire(&cctx->valid_attributes))
		goto done;

	mutex_lock(&cctx->attr_lock);
	if (smp_load_acquire(&cctx->valid_attributes))
		goto unlock;

	dsp_attributes = kzalloc(FASTRPC_MAX_DSP_ATTRIBUTES_LEN, GFP_KERNEL);
	if (!dsp_attributes) {
		err = -ENOMEM;
		goto unlock;
	}

	err = fastrpc_get_info_from_dsp(fl, dsp_attributes, FASTRPC_MAX_DSP_ATTRIBUTES);
	if (err == DSP_UNSUPPORTED_API) {
		dev_info(cctx->dev,
			 "Warning: DSP capabilities not supported\n");
		err = -EOPNOTSUPP;
		goto free_attr;
	} else if (err) {
		dev_err_ratelimited(cctx->dev, "Error: dsp information is incorrect err: %d\n", err);
		goto free_attr;
	}

	memcpy(cctx->dsp_attributes, dsp_attributes, FASTRPC_MAX_DSP_ATTRIBUTES_LEN);
	smp_store_release(&cctx->valid_attributes, true);
free_attr:
	kfree(dsp_attributes);
unlock:
	mutex_unlock(&cctx->attr_lock);
	if (err)
		return err;
done:
	cap->capability = cctx->dsp_attributes[attribute_id];
	return 0;
}

static int fastrpc_set_option(char __user *argp)
{
	struct fastrpc_ioctl_set_option opt = {0};
	int i;

	if (copy_from_user(&opt, argp, sizeof(opt)))
		return -EFAULT;

	for (i = 0; i < ARRAY_SIZE(opt.reserved); i++) {
		if (opt.reserved[i] != 0)
			return -EINVAL;
	}

	if (opt.request_id != FASTRPC_POLL_MODE)
		return -EINVAL;

	return -EOPNOTSUPP;
}

static int fastrpc_get_dsp_info(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_ioctl_capability cap = {0};
	int err = 0;

	if (copy_from_user(&cap, argp, sizeof(cap)))
		return  -EFAULT;

	cap.capability = 0;

	if (cap.attribute_id >= FASTRPC_MAX_DSP_ATTRIBUTES) {
		dev_dbg(fl->cctx->dev, "Error: invalid attribute: %d\n",
			cap.attribute_id);
		return -EOVERFLOW;
	}

	err = fastrpc_get_info_from_kernel(&cap, fl);
	if (err)
		return err;

	if (copy_to_user(argp, &cap, sizeof(cap)))
		return -EFAULT;

	return 0;
}

static int fastrpc_munmap_on_dsp(struct fastrpc_user *fl, u64 raddr, u64 size)
{
	struct fastrpc_munmap_req_msg req = {
		.client_id = fl->client_id,
		.size = size,
		.vaddr = raddr,
	};
	struct fastrpc_invoke_args arg = {
		.ptr = (uintptr_t)&req, .length = sizeof(req), .fd = -1,
	};
	u32 sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_MUNMAP, 1, 0);

	return fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE, sc, &arg);
}

static int fastrpc_req_munmap_impl(struct fastrpc_user *fl, struct fastrpc_buf *buf)
{
	struct device *dev = fl->sctx->dev;
	int err;

	err = fastrpc_munmap_on_dsp(fl, buf->raddr, buf->size);
	if (!err) {
		dev_dbg(dev, "unmmap\tpt 0x%09lx OK\n", buf->raddr);
		fastrpc_buf_free(buf);
	} else {
		dev_err_ratelimited(dev, "unmmap\tpt 0x%09lx ERROR\n", buf->raddr);
	}

	return err;
}

static int fastrpc_req_munmap(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_buf *buf = NULL, *iter, *b;
	struct fastrpc_req_munmap req;
	struct device *dev = fl->sctx->dev;
	int err;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;

	spin_lock(&fl->lock);
	list_for_each_entry_safe(iter, b, &fl->mmaps, node) {
		if ((iter->raddr == req.vaddrout) && (iter->size == req.size)) {
			list_del(&iter->node);
			buf = iter;
			break;
		}
	}
	spin_unlock(&fl->lock);

	if (!buf) {
		dev_dbg(dev, "mmap\t\tpt 0x%09llx [len 0x%08llx] not in list\n",
			req.vaddrout, req.size);
		return -EINVAL;
	}

	err = fastrpc_req_munmap_impl(fl, buf);
	if (err) {
		spin_lock(&fl->lock);
		list_add_tail(&buf->node, &fl->mmaps);
		spin_unlock(&fl->lock);
	}

	return err;
}

static int fastrpc_mmap_on_dsp(struct fastrpc_user *fl, struct fastrpc_req_mmap *req,
			       dma_addr_t addr, u64 size)
{
	struct fastrpc_phy_page page = { .addr = addr, .size = size };
	struct fastrpc_mmap_req_msg msg = {
		.client_id = fl->client_id,
		.flags = req->flags,
		.vaddr = req->vaddrin,
		.num = sizeof(page),
	};
	struct fastrpc_mmap_rsp_msg rsp;
	struct fastrpc_invoke_args args[] = {
		{ .ptr = (uintptr_t)&msg, .length = sizeof(msg), .fd = -1 },
		{ .ptr = (uintptr_t)&page, .length = sizeof(page), .fd = -1 },
		{ .ptr = (uintptr_t)&rsp, .length = sizeof(rsp), .fd = -1 },
	};
	u32 sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_MMAP, 2, 1);
	int err;

	err = fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE, sc, args);
	if (!err)
		req->vaddrout = rsp.vaddr;

	return err;
}

static int fastrpc_req_mmap(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_buf *buf = NULL;
	struct fastrpc_req_mmap req;
	struct device *dev = fl->sctx->dev;
	int err;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;

	if (req.flags != ADSP_MMAP_ADD_PAGES) {
		dev_dbg(dev, "flag not supported 0x%x\n", req.flags);

		return -EINVAL;
	}

	if (req.vaddrin) {
		dev_dbg(dev, "adding user allocated pages is not supported\n");
		return -EINVAL;
	}

	err = fastrpc_buf_alloc(fl, dev, req.size, &buf);

	if (err) {
		dev_err_ratelimited(dev, "failed to allocate buffer\n");
		return err;
	}

	err = fastrpc_mmap_on_dsp(fl, &req, buf->dma_addr, buf->size);
	if (err) {
		dev_err_ratelimited(dev, "mmap error (len 0x%08llx)\n", buf->size);
		fastrpc_buf_free(buf);
		return err;
	}

	buf->raddr = req.vaddrout;
	if (copy_to_user(argp, &req, sizeof(req))) {
		if (!fastrpc_req_munmap_impl(fl, buf))
			return -EFAULT;
		err = -EFAULT;
	}

	dev_dbg(dev, "mmap\t\tpt 0x%09lx OK [len 0x%08llx]\n",
		buf->raddr, buf->size);

	spin_lock(&fl->lock);
	list_add_tail(&buf->node, &fl->mmaps);
	spin_unlock(&fl->lock);

	return err;
}

static int fastrpc_req_mem_unmap_impl(struct fastrpc_user *fl, struct fastrpc_mem_unmap *req)
{
	struct fastrpc_invoke_args args[1] = { [0] = { 0 } };
	struct fastrpc_map *map = NULL, *iter;
	struct fastrpc_mem_unmap_req_msg req_msg = { 0 };
	int err = 0;
	u32 sc;
	struct device *dev = fl->sctx->dev;

	spin_lock(&fl->lock);
	if (req->fd >= 0) {
		hash_for_each_possible(fl->map_hash, iter, fd_node, req->fd) {
			if (iter->fd == req->fd && iter->raddr == req->vaddr) {
				map = iter;
				break;
			}
		}
	} else {
		list_for_each_entry(iter, &fl->maps, node) {
			if (iter->raddr == req->vaddr) {
				map = iter;
				break;
			}
		}
	}
	spin_unlock(&fl->lock);

	if (!map) {
		dev_dbg(dev, "map not in list\n");
		return -EINVAL;
	}

	req_msg.client_id = fl->client_id;
	req_msg.len = map->len;
	req_msg.vaddrin = map->raddr;
	req_msg.fd = map->fd;

	args[0].ptr = (u64) (uintptr_t) &req_msg;
	args[0].length = sizeof(req_msg);

	sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_MEM_UNMAP, 1, 0);
	err = fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE, sc,
				      &args[0]);
	if (err) {
		dev_err_ratelimited(dev, "unmmap\tpt fd = %d, 0x%09llx error\n",
				    map->fd, map->raddr);
		return err;
	}
	fastrpc_map_put(map);

	return 0;
}

static int fastrpc_req_mem_unmap(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_mem_unmap req;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;

	return fastrpc_req_mem_unmap_impl(fl, &req);
}

static int fastrpc_req_mem_map(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_invoke_args args[4] = { [0 ... 3] = { 0 } };
	struct fastrpc_mem_map_req_msg req_msg = { 0 };
	struct fastrpc_mmap_rsp_msg rsp_msg = { 0 };
	struct fastrpc_mem_unmap req_unmap = { 0 };
	struct fastrpc_phy_page pages = { 0 };
	struct fastrpc_mem_map req;
	struct device *dev = fl->sctx->dev;
	struct fastrpc_map *map = NULL;
	int err;
	u32 sc;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;

	/* create SMMU mapping */
	err = fastrpc_map_create(fl, req.fd, req.length, 0, &map);
	if (err) {
		dev_dbg(dev, "failed to map buffer, fd = %d\n", req.fd);
		return err;
	}

	req_msg.client_id = fl->client_id;
	req_msg.fd = req.fd;
	req_msg.offset = req.offset;
	req_msg.vaddrin = req.vaddrin;
	map->va = (void *) (uintptr_t) req.vaddrin;
	req_msg.flags = req.flags;
	req_msg.num = sizeof(pages);
	req_msg.data_len = 0;

	args[0].ptr = (u64) (uintptr_t) &req_msg;
	args[0].length = sizeof(req_msg);

	pages.addr = map->dma_addr;
	pages.size = map->len;

	args[1].ptr = (u64) (uintptr_t) &pages;
	args[1].length = sizeof(pages);

	args[2].ptr = (u64) (uintptr_t) &pages;
	args[2].length = 0;

	args[3].ptr = (u64) (uintptr_t) &rsp_msg;
	args[3].length = sizeof(rsp_msg);

	sc = FASTRPC_SCALARS(FASTRPC_RMID_INIT_MEM_MAP, 3, 1);
	err = fastrpc_internal_invoke(fl, true, FASTRPC_INIT_HANDLE, sc, &args[0]);
	if (err) {
		dev_err_ratelimited(dev, "mem mmap error, fd %d, vaddr %llx, size %lld\n",
				    req.fd, req.vaddrin, map->len);
		goto err_invoke;
	}

	/* update the buffer to be able to deallocate the memory on the DSP */
	map->raddr = rsp_msg.vaddr;

	/* let the client know the address to use */
	req.vaddrout = rsp_msg.vaddr;

	if (copy_to_user((void __user *)argp, &req, sizeof(req))) {
		/* unmap the memory and release the buffer */
		req_unmap.fd = req.fd;
		req_unmap.vaddr = (uintptr_t) rsp_msg.vaddr;
		req_unmap.length = map->len;
		fastrpc_req_mem_unmap_impl(fl, &req_unmap);
		return -EFAULT;
	}

	return 0;

err_invoke:
	fastrpc_map_put(map);

	return err;
}

static long fastrpc_device_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct fastrpc_user *fl = (struct fastrpc_user *)file->private_data;
	char __user *argp = (char __user *)arg;
	int err;

	switch (cmd) {
	case FASTRPC_IOCTL_INVOKE:
		err = fastrpc_invoke(fl, argp);
		break;
	case FASTRPC_IOCTL_INIT_ATTACH:
		err = fastrpc_init_attach(fl, ROOT_PD);
		break;
	case FASTRPC_IOCTL_INIT_ATTACH_SNS:
		err = fastrpc_init_attach(fl, SENSORS_PD);
		break;
	case FASTRPC_IOCTL_INIT_CREATE_STATIC:
		err = fastrpc_init_create_static_process(fl, argp);
		break;
	case FASTRPC_IOCTL_INIT_CREATE:
		err = fastrpc_init_create_process(fl, argp);
		break;
	case FASTRPC_IOCTL_ALLOC_DMA_BUFF:
		err = fastrpc_dmabuf_alloc(fl, argp);
		break;
	case FASTRPC_IOCTL_MMAP:
		err = fastrpc_req_mmap(fl, argp);
		break;
	case FASTRPC_IOCTL_MUNMAP:
		err = fastrpc_req_munmap(fl, argp);
		break;
	case FASTRPC_IOCTL_MEM_MAP:
		err = fastrpc_req_mem_map(fl, argp);
		break;
	case FASTRPC_IOCTL_MEM_UNMAP:
		err = fastrpc_req_mem_unmap(fl, argp);
		break;
	case FASTRPC_IOCTL_SET_OPTION:
		err = fastrpc_set_option(argp);
		break;
	case FASTRPC_IOCTL_GET_DSP_INFO:
		err = fastrpc_get_dsp_info(fl, argp);
		break;
	default:
		err = -ENOTTY;
		break;
	}

	return err;
}

static const struct file_operations fastrpc_fops = {
	.owner = THIS_MODULE,
	.open = fastrpc_device_open,
	.release = fastrpc_device_release,
	.unlocked_ioctl = fastrpc_device_ioctl,
	.compat_ioctl = fastrpc_device_ioctl,
};

static int fastrpc_legacy_open(struct inode *inode, struct file *file)
{
	struct fastrpc_device *fdev = miscdev_to_fdevice(file->private_data);
	struct fastrpc_user *fl;

	fl = fastrpc_user_alloc(fdev->secure);
	if (!fl)
		return -ENOMEM;

	fl->legacy = true;
	file->private_data = fl;
	return 0;
}

static int fastrpc_legacy_release(struct inode *inode, struct file *file)
{
	struct fastrpc_user *fl = file->private_data;
	struct fastrpc_channel_ctx *cctx = fl->cctx;
	unsigned long flags;
	bool has_mappings;
	int err = 0;

	if (fl->dsp_initialized || fl->init_mem)
		err = fastrpc_release_current_dsp_process(fl);
	if (fl->wake_source)
		wakeup_source_unregister(fl->wake_source);
	if (err) {
		spin_lock_irqsave(&cctx->lock, flags);
		spin_lock(&fl->lock);
		has_mappings = !list_empty(&fl->maps) || !list_empty(&fl->mmaps);
		spin_unlock(&fl->lock);
		if (cctx->rpdev && (fl->init_mem || has_mappings)) {
			/* Keep mapped pages until the DSP stops using this channel. */
			list_add_tail(&fl->orphan, &cctx->orphaned_users);
			fl = NULL;
		}
		spin_unlock_irqrestore(&cctx->lock, flags);
	}
	if (fl)
		fastrpc_user_put(fl);

	return 0;
}

static int fastrpc_legacy_getinfo(struct fastrpc_user *fl, u32 __user *argp)
{
	struct fastrpc_channel_ctx *cctx;
	u32 domain, info = 0;
	int err = 0;

	if (get_user(domain, argp))
		return -EFAULT;

	mutex_lock(&fl->mutex);
	mutex_lock(&fastrpc_legacy_lock);
	if (fl->cctx) {
		cctx = fl->cctx;
		if (fastrpc_legacy_channels[cctx->domain_id] != cctx)
			err = -ENOTCONN;
	} else if (domain >= ARRAY_SIZE(fastrpc_legacy_channels)) {
		err = -ECHRNG;
	} else if (!fl->is_secure_dev && domain != CDSP_DOMAIN_ID) {
		err = -EACCES;
	} else {
		cctx = fastrpc_legacy_channels[domain];
		if (!cctx)
			err = -ENODEV;
		else
			err = fastrpc_user_bind(fl, cctx, task_tgid_nr(current));
	}
	if (!err)
		info = fl->sctx->iommu_mapped;
	mutex_unlock(&fastrpc_legacy_lock);
	mutex_unlock(&fl->mutex);

	if (err == -EBUSY)
		return -EUSERS;
	return err ?: put_user(info, argp);
}

static int fastrpc_legacy_read_init(unsigned int cmd, void __user *argp,
				    struct fastrpc_legacy_init_attrs *init)
{
	if (in_compat_syscall()) {
		struct fastrpc_compat_init_attrs compat = {};

		if (cmd != FASTRPC_LEGACY_COMPAT_IOCTL_INIT &&
		    cmd != FASTRPC_LEGACY_COMPAT_IOCTL_INIT_ATTRS)
			return -ENOTTY;
		if (copy_from_user(&compat, argp, _IOC_SIZE(cmd)))
			return -EFAULT;

		init->init.flags = compat.init.flags;
		init->init.file = compat.init.file;
		init->init.filelen = compat.init.filelen;
		init->init.filefd = compat.init.filefd;
		init->init.mem = compat.init.mem;
		init->init.memlen = compat.init.memlen;
		init->init.memfd = compat.init.memfd;
		init->attrs = compat.attrs;
		init->siglen = compat.siglen;
		return 0;
	}

	if (cmd != FASTRPC_LEGACY_IOCTL_INIT && cmd != FASTRPC_LEGACY_IOCTL_INIT_ATTRS)
		return -ENOTTY;
	return copy_from_user(init, argp, _IOC_SIZE(cmd)) ? -EFAULT : 0;
}

static int fastrpc_legacy_create_process(struct fastrpc_user *fl,
					 const struct fastrpc_legacy_init_attrs *legacy)
{
	struct fastrpc_init_create init = {
		.file = legacy->init.file,
		.filelen = legacy->init.filelen,
		.filefd = legacy->init.filefd,
		.attrs = legacy->attrs,
		.siglen = legacy->siglen,
	};
	bool unsigned_module = init.attrs & FASTRPC_MODE_UNSIGNED_MODULE;

	if (!fl->is_secure_dev && (!fl->cctx->unsigned_support || !unsigned_module))
		return -ECONNREFUSED;
	if (unsigned_module && !fl->cctx->unsigned_support)
		return -EOPNOTSUPP;
	if (legacy->init.mem || init.siglen > init.filelen)
		return -EINVAL;
	if (init.filelen && (init.filefd < 0 ||
	    !access_ok(u64_to_user_ptr(init.file), init.filelen)))
		return -EFAULT;
	return fastrpc_create_process(fl, &init);
}

static int fastrpc_legacy_init_process(struct fastrpc_user *fl, unsigned int cmd,
				       void __user *argp)
{
	struct fastrpc_legacy_init_attrs init = {};
	struct fastrpc_init_create_static static_init;
	int err, pd;

	err = fastrpc_legacy_read_init(cmd, argp, &init);
	if (err)
		return err;
	if (init.init.filelen >= INIT_FILELEN_MAX || init.init.memlen >= INIT_LEGACY_MEMLEN_MAX)
		return -EINVAL;

	mutex_lock(&fl->mutex);
	if (!fl->cctx) {
		err = -EBADR;
		goto unlock;
	}
	if (fl->dsp_initialized || fl->init_mem) {
		err = -EALREADY;
		goto unlock;
	}

	switch (init.init.flags) {
	case FASTRPC_LEGACY_INIT_ATTACH:
	case FASTRPC_LEGACY_INIT_ATTACH_SENSORS:
		pd = init.init.flags == FASTRPC_LEGACY_INIT_ATTACH ? ROOT_PD : SENSORS_PD;
		err = fl->is_secure_dev ? fastrpc_init_attach(fl, pd) : -ECONNREFUSED;
		break;
	case FASTRPC_LEGACY_INIT_CREATE:
		err = fastrpc_legacy_create_process(fl, &init);
		break;
	case FASTRPC_LEGACY_INIT_CREATE_STATIC:
		if (!fl->is_secure_dev) {
			err = -ECONNREFUSED;
			break;
		}
		if (fl->cctx->domain_id != ADSP_DOMAIN_ID) {
			err = -EOPNOTSUPP;
			break;
		}
		static_init.name = init.init.file;
		static_init.namelen = init.init.filelen;
		static_init.memlen = init.init.memlen;
		err = fastrpc_create_static_process(fl, &static_init);
		break;
	default:
		err = -ENOTTY;
		break;
	}
	if (!err) {
		fl->cdsp_nomap_allowed = init.init.flags == FASTRPC_LEGACY_INIT_CREATE &&
					 fl->is_secure_dev &&
					 fl->cctx->domain_id == CDSP_DOMAIN_ID &&
					 !(init.attrs & FASTRPC_MODE_UNSIGNED_MODULE);
		fl->dsp_initialized = true;
	}

unlock:
	mutex_unlock(&fl->mutex);

	return err;
}

static int fastrpc_legacy_setmode(struct fastrpc_user *fl, u32 mode)
{
	int err = 0;

	/* Both scheduling modes used the same DSP transport in the old driver. */
	if (mode == FASTRPC_LEGACY_MODE_PARALLEL || mode == FASTRPC_LEGACY_MODE_SERIAL)
		return 0;
	if (mode == FASTRPC_LEGACY_MODE_PROFILE) {
		WRITE_ONCE(fl->profile, true);
		return 0;
	}
	if (mode != FASTRPC_LEGACY_MODE_SESSION)
		return -ENOTTY;

	mutex_lock(&fl->mutex);
	if (!fl->cctx)
		err = -EBADR;
	else if (fl->dsp_initialized || fl->init_mem)
		err = -EALREADY;
	else
		fl->client_id |= FASTRPC_LEGACY_SESSION_BIT;
	mutex_unlock(&fl->mutex);

	return err;
}

static int fastrpc_legacy_read_invoke(unsigned int cmd, void __user *argp,
				      struct fastrpc_legacy_invoke *inv)
{
	size_t size, ptrs;

	if (_IOC_TYPE(cmd) != 'R' || _IOC_DIR(cmd) != (_IOC_READ | _IOC_WRITE))
		return -ENOTTY;

	switch (_IOC_NR(cmd)) {
	case FASTRPC_LEGACY_INVOKE:
		ptrs = 1;
		break;
	case FASTRPC_LEGACY_INVOKE_FD:
		ptrs = 2;
		break;
	case FASTRPC_LEGACY_INVOKE_ATTRS:
		ptrs = 3;
		break;
	case FASTRPC_LEGACY_INVOKE_CRC:
		ptrs = 4;
		break;
	default:
		return -ENOTTY;
	}

	if (in_compat_syscall()) {
		struct fastrpc_compat_invoke compat = {};

		size = offsetof(struct fastrpc_compat_invoke, args) + ptrs * sizeof(compat.args);
		if (_IOC_SIZE(cmd) != size)
			return -ENOTTY;
		if (copy_from_user(&compat, argp, size))
			return -EFAULT;

		inv->handle = compat.handle;
		inv->sc = compat.sc;
		inv->args = compat.args;
		inv->fds = compat.fds;
		inv->attrs = compat.attrs;
		inv->crc = compat.crc;
		return 0;
	}

	size = offsetof(struct fastrpc_legacy_invoke, args) + ptrs * sizeof(inv->args);
	if (_IOC_SIZE(cmd) != size)
		return -ENOTTY;
	return copy_from_user(inv, argp, size) ? -EFAULT : 0;
}

static noinline int fastrpc_legacy_copy_args(const struct fastrpc_legacy_invoke *inv,
					     unsigned int nscalars, unsigned int nbufs,
					     struct fastrpc_invoke_args *args)
{
	union {
		struct fastrpc_legacy_arg native[FASTRPC_STACK_ARGS];
		struct fastrpc_compat_arg compat[FASTRPC_STACK_ARGS];
	} ra;
	s32 fds[FASTRPC_STACK_ARGS];
	u32 attrs[FASTRPC_STACK_ARGS];
	s32 __user *ufds = (s32 __user *)inv->fds;
	u32 __user *uattrs = (u32 __user *)inv->attrs;
	bool compat = in_compat_syscall();
	unsigned int done = 0;

	while (done < nscalars) {
		unsigned int chunk = min_t(unsigned int, nscalars - done, FASTRPC_STACK_ARGS);
		unsigned int j;

		if (compat) {
			struct fastrpc_compat_arg __user *uargs = (void __user *)inv->args;

			if (copy_from_user(ra.compat, &uargs[done], chunk * sizeof(ra.compat[0])))
				return -EFAULT;
		} else {
			struct fastrpc_legacy_arg __user *uargs = (void __user *)inv->args;

			if (copy_from_user(ra.native, &uargs[done], chunk * sizeof(ra.native[0])))
				return -EFAULT;
		}

		if (ufds && copy_from_user(fds, &ufds[done], chunk * sizeof(fds[0])))
			return -EFAULT;
		if (uattrs && copy_from_user(attrs, &uattrs[done], chunk * sizeof(attrs[0])))
			return -EFAULT;

		for (j = 0; j < chunk; j++) {
			unsigned int i = done + j;
			struct fastrpc_invoke_args *arg = &args[i];

			if (compat) {
				arg->ptr = ra.compat[j].ptr;
				arg->length = ra.compat[j].length;
			} else {
				arg->ptr = ra.native[j].ptr;
				arg->length = ra.native[j].length;
			}
			arg->fd = ufds ? fds[j] : -1;
			arg->attr = uattrs ? attrs[j] : 0;

			if (arg->fd < -1)
				return -EBADF;
			if (arg->attr & ~(FASTRPC_LEGACY_ATTR_NOVA |
					  FASTRPC_LEGACY_ATTR_NON_COHERENT |
					  FASTRPC_LEGACY_ATTR_COHERENT |
					  FASTRPC_LEGACY_ATTR_KEEP_MAP |
					  FASTRPC_LEGACY_ATTR_NOMAP))
				return -EOPNOTSUPP;
			if (arg->attr & FASTRPC_LEGACY_ATTR_NOMAP) {
				if (i < nbufs || i >= nbufs + REMOTE_SCALARS_INHANDLES(inv->sc) ||
				    inv->handle <= FASTRPC_MAX_STATIC_HANDLE ||
				    arg->attr != (FASTRPC_LEGACY_ATTR_NOVA |
						  FASTRPC_LEGACY_ATTR_NOMAP) ||
				    arg->fd <= 0 || !arg->length)
					return -EINVAL;
			}
			if (i >= nbufs && (!arg->fd || arg->ptr > U32_MAX ||
					   arg->length > U32_MAX))
				return -EINVAL;
		}
		done += chunk;
	}

	return 0;
}

static int fastrpc_legacy_invoke(struct fastrpc_user *fl, unsigned int cmd, void __user *argp)
{
	struct fastrpc_invoke_args stack_args[FASTRPC_STACK_ARGS];
	struct fastrpc_legacy_invoke inv = {};
	struct fastrpc_invoke_args *args = NULL;
	unsigned int nscalars, nbufs;
	bool ready;
	int err;

	err = fastrpc_legacy_read_invoke(cmd, argp, &inv);
	if (err)
		return err;

	mutex_lock(&fl->mutex);
	ready = fl->dsp_initialized;
	mutex_unlock(&fl->mutex);
	if (!ready)
		return -EBADR;

	nscalars = REMOTE_SCALARS_LENGTH(inv.sc);
	nbufs = REMOTE_SCALARS_INBUFS(inv.sc) + REMOTE_SCALARS_OUTBUFS(inv.sc);
	if (nscalars) {
		if (nscalars <= ARRAY_SIZE(stack_args)) {
			args = stack_args;
		} else {
			args = kzalloc_objs(*args, nscalars);
			if (!args)
				return -ENOMEM;
		}
		err = fastrpc_legacy_copy_args(&inv, nscalars, nbufs, args);
		if (err)
			goto free;
	}
	err = fastrpc_do_invoke(fl, false, inv.handle, inv.sc, fl->pd, args, (u32 __user *)inv.crc);

free:
	if (args != stack_args)
		kfree(args);
	return err;
}

static int fastrpc_legacy_control(struct fastrpc_user *fl,
				   struct fastrpc_legacy_control __user *argp)
{
	struct fastrpc_legacy_control req;
	int err = 0;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;
	if (req.request == FASTRPC_LEGACY_CONTROL_KALLOC)
		return put_user(1, &argp->value[0]);
	if (req.request == FASTRPC_LEGACY_CONTROL_LATENCY)
		return req.value[0] <= 1 ? 0 : -EINVAL;

	mutex_lock(&fl->mutex);
	switch (req.request) {
	case FASTRPC_LEGACY_CONTROL_WAKELOCK:
		if (!IS_ENABLED(CONFIG_PM_SLEEP)) {
			err = -EOPNOTSUPP;
			break;
		}
		if (req.value[0] && !fl->wake_source) {
			fl->wake_source = wakeup_source_register(NULL, "adsprpc-smd");
			if (!fl->wake_source) {
				err = -ENOMEM;
				break;
			}
		}
		scoped_guard(spinlock_irqsave, &fl->wake_lock)
			WRITE_ONCE(fl->wake_enabled, req.value[0] != 0);
		break;
	default:
		err = -EBADRQC;
		break;
	}
	mutex_unlock(&fl->mutex);

	return err;
}

static int fastrpc_legacy_get_dsp_info(struct fastrpc_user *fl, void __user *argp)
{
	struct fastrpc_legacy_dsp_capabilities cap = {};
	int err;

	if (get_user(cap.domain, (u32 __user *)argp))
		return -EFAULT;

	mutex_lock(&fl->mutex);
	if (!fl->cctx)
		err = -EBADR;
	else if (fl->cctx->domain_id != cap.domain)
		err = -ECHRNG;
	else
		err = fastrpc_get_info_from_dsp(fl, cap.attrs, ARRAY_SIZE(cap.attrs));
	mutex_unlock(&fl->mutex);

	if (err == DSP_UNSUPPORTED_API)
		return -EOPNOTSUPP;
	if (err)
		return err;
	cap.attrs[0] = 1;
	return copy_to_user(argp, &cap, sizeof(cap)) ? -EFAULT : 0;
}

static int fastrpc_legacy_getperf(struct fastrpc_user *fl, unsigned int cmd, void __user *argp)
{
	static const char keys[] =
		"count:flush:map:copy:rpmsg:getargs:putargs:invalidate:invoke:tid:ptr";
	struct fastrpc_legacy_getperf req;
	struct fastrpc_legacy_perf *perf;
	u32 __user *numkeys;

	if (in_compat_syscall() && cmd == FASTRPC_LEGACY_COMPAT_IOCTL_GETPERF) {
		struct fastrpc_compat_getperf __user *u = argp;
		struct fastrpc_compat_getperf data;

		if (copy_from_user(&data, u, sizeof(data)))
			return -EFAULT;
		req.data = data.data;
		req.keys = data.keys;
		numkeys = &u->numkeys;
	} else if (!in_compat_syscall() && cmd == FASTRPC_LEGACY_IOCTL_GETPERF) {
		struct fastrpc_legacy_getperf __user *u = argp;

		if (copy_from_user(&req, u, sizeof(req)))
			return -EFAULT;
		numkeys = &u->numkeys;
	} else {
		return -ENOTTY;
	}

	if (req.keys && copy_to_user(u64_to_user_ptr(req.keys), keys, sizeof(keys)))
		return -EFAULT;
	if (req.data) {
		perf = xa_load(&fl->perf, task_pid_nr(current));
		if (perf) {
			u64 vals[FASTRPC_PERF_TID + 1];
			int i;

			for (i = 0; i < ARRAY_SIZE(vals); i++)
				vals[i] = atomic64_read(&perf->values[i]);
			if (copy_to_user(u64_to_user_ptr(req.data), vals, sizeof(vals)))
				return -EFAULT;
		}
	}

	/* The legacy count includes two link pointers in addition to the counters. */
	return put_user(FASTRPC_LEGACY_PERF_NUM_KEYS, numkeys);
}

static int fastrpc_legacy_map(struct fastrpc_user *fl, struct fastrpc_req_mmap *req)
{
	struct fastrpc_buf *buf = NULL;
	struct fastrpc_map *map = NULL;
	int err;

	if (!req->size || req->size >= FASTRPC_LEGACY_MAX_MAP_SIZE)
		return -EINVAL;
	if (!fl->sctx->iommu_mapped)
		return -EOPNOTSUPP;

	switch (req->flags) {
	case ADSP_MMAP_ADD_PAGES:
		if (req->vaddrin)
			return -EINVAL;
		err = fastrpc_buf_alloc(fl, fl->sctx->dev, req->size, &buf);
		if (err)
			return err;
		err = fastrpc_mmap_on_dsp(fl, req, buf->dma_addr, buf->size);
		if (err && err != -ETIMEDOUT) {
			fastrpc_buf_free(buf);
			return err;
		}
		buf->raddr = req->vaddrout;
		spin_lock(&fl->lock);
		list_add_tail(&buf->node, &fl->mmaps);
		spin_unlock(&fl->lock);
		break;
	case 0:
	case ADSP_MMAP_DMA_BUFFER:
		err = fastrpc_map_attach(fl, req->fd, req->size, 0, false, &map);
		if (err)
			return err;
		if (map->size >= FASTRPC_LEGACY_MAX_MAP_SIZE) {
			fastrpc_map_put(map);
			return -EINVAL;
		}
		err = fastrpc_mmap_on_dsp(fl, req, map->dma_addr, map->size);
		if (err && err != -ETIMEDOUT) {
			fastrpc_map_put(map);
			return err;
		}
		map->raddr = req->vaddrout;
		map->legacy_mmap = true;
		break;
	default:
		return -EOPNOTSUPP;
	}

	return err ?: (req->vaddrout ? 0 : -EIO);
}

static int fastrpc_legacy_unmap(struct fastrpc_user *fl, u64 raddr, u64 size)
{
	struct fastrpc_map *map = NULL, *iter;
	struct fastrpc_buf *buf = NULL, *iter_buf, *b;
	int err;

	if (!raddr || !size)
		return -EINVAL;

	spin_lock(&fl->lock);
	list_for_each_entry_safe(iter_buf, b, &fl->mmaps, node) {
		if (iter_buf->raddr == raddr && iter_buf->size == size) {
			list_del_init(&iter_buf->node);
			buf = iter_buf;
			break;
		}
	}
	spin_unlock(&fl->lock);

	if (buf) {
		err = fastrpc_munmap_on_dsp(fl, raddr, buf->size);
		if (!err) {
			fastrpc_buf_free(buf);
		} else {
			spin_lock(&fl->lock);
			list_add_tail(&buf->node, &fl->mmaps);
			spin_unlock(&fl->lock);
		}
		return err;
	}

	spin_lock(&fl->lock);
	list_for_each_entry(iter, &fl->maps, node) {
		if (iter->raddr == raddr && iter->len == size) {
			map = iter;
			break;
		}
	}
	spin_unlock(&fl->lock);
	if (!map)
		return -EINVAL;

	err = fastrpc_munmap_on_dsp(fl, raddr, map->size);
	if (!err) {
		map->raddr = 0;
		map->legacy_mmap = false;
		fastrpc_map_put(map);
	}
	return err;
}

static int fastrpc_legacy_mmap_ioctl(struct fastrpc_user *fl, unsigned int cmd,
				     void __user *argp)
{
	struct fastrpc_req_mmap req = {};
	u32 __user *out32 = NULL;
	u64 __user *out64 = NULL;
	int err;

	if (in_compat_syscall() && cmd == FASTRPC_LEGACY_COMPAT_IOCTL_MMAP) {
		struct fastrpc_compat_mmap __user *u = argp;
		struct fastrpc_compat_mmap data;

		if (copy_from_user(&data, u, sizeof(data)))
			return -EFAULT;
		req.fd = data.fd;
		req.flags = data.flags;
		req.vaddrin = data.vaddrin;
		req.size = data.size;
		out32 = &u->vaddrout;
	} else if (in_compat_syscall() && cmd == FASTRPC_LEGACY_COMPAT_IOCTL_MMAP_64) {
		struct fastrpc_compat_mmap64 __user *u = argp;
		struct fastrpc_compat_mmap64 data;

		if (copy_from_user(&data, u, sizeof(data)))
			return -EFAULT;
		req.fd = data.fd;
		req.flags = data.flags;
		req.vaddrin = data.vaddrin;
		req.size = data.size;
		out64 = &u->vaddrout;
	} else if (!in_compat_syscall() && (cmd == FASTRPC_LEGACY_IOCTL_MMAP ||
					    cmd == FASTRPC_LEGACY_IOCTL_MMAP_64)) {
		struct fastrpc_req_mmap __user *u = argp;

		if (copy_from_user(&req, u, sizeof(req)))
			return -EFAULT;
		req.vaddrout = 0;
		out64 = &u->vaddrout;
	} else {
		return -ENOTTY;
	}

	mutex_lock(&fl->mutex);
	err = fl->dsp_initialized ? fastrpc_legacy_map(fl, &req) : -EHOSTDOWN;
	if (err)
		goto unlock;

	if (out64)
		err = put_user(req.vaddrout, out64);
	else if (req.vaddrout > U32_MAX)
		err = -EOVERFLOW;
	else
		err = put_user((u32)req.vaddrout, out32);
	if (err)
		fastrpc_legacy_unmap(fl, req.vaddrout, req.size);

unlock:
	mutex_unlock(&fl->mutex);
	return err;
}

static int fastrpc_legacy_munmap_ioctl(struct fastrpc_user *fl, unsigned int cmd,
				       void __user *argp)
{
	struct fastrpc_req_munmap req;
	int err;

	if (in_compat_syscall() && cmd == FASTRPC_LEGACY_COMPAT_IOCTL_MUNMAP) {
		struct fastrpc_compat_munmap data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		req.vaddrout = data.vaddrout;
		req.size = data.size;
	} else if (in_compat_syscall() && cmd == FASTRPC_LEGACY_COMPAT_IOCTL_MUNMAP_64) {
		struct fastrpc_compat_munmap64 data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		req.vaddrout = data.vaddrout;
		req.size = data.size;
	} else if (!in_compat_syscall() && (cmd == FASTRPC_LEGACY_IOCTL_MUNMAP ||
					    cmd == FASTRPC_LEGACY_IOCTL_MUNMAP_64)) {
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;
	} else {
		return -ENOTTY;
	}

	mutex_lock(&fl->mutex);
	err = fl->dsp_initialized ? fastrpc_legacy_unmap(fl, req.vaddrout, req.size) : -EHOSTDOWN;
	mutex_unlock(&fl->mutex);

	return err;
}

static int fastrpc_legacy_munmap_fd(struct fastrpc_user *fl, unsigned int cmd, void __user *argp)
{
	struct fastrpc_legacy_munmap_fd req;
	struct fastrpc_map *map;
	struct dma_buf *buf;
	u64 end;
	int err = -ENOENT;

	if (in_compat_syscall() && cmd == FASTRPC_LEGACY_COMPAT_IOCTL_MUNMAP_FD) {
		struct fastrpc_compat_munmap_fd data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		req.fd = data.fd;
		req.va = data.va;
		req.len = data.len;
	} else if (!in_compat_syscall() && cmd == FASTRPC_LEGACY_IOCTL_MUNMAP_FD) {
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;
	} else {
		return -ENOTTY;
	}

	if (req.len < 0 || check_add_overflow(req.va, (u64)req.len, &end))
		return -EINVAL;
	mutex_lock(&fl->mutex);
	if (!fl->dsp_initialized) {
		err = -EHOSTDOWN;
		goto unlock;
	}
	buf = dma_buf_get(req.fd);
	if (IS_ERR(buf)) {
		err = PTR_ERR(buf);
		goto unlock;
	}
	do {
		struct fastrpc_map *maps[FASTRPC_STACK_ARGS];
		struct hlist_node *tmp;
		unsigned int i, n = 0;

		spin_lock(&fl->lock);
		hash_for_each_possible_safe(fl->map_hash, map, tmp, fd_node, req.fd) {
			if (map->fd == req.fd && map->buf == buf && map->keep_map &&
			    req.len <= map->size) {
				map->keep_map = false;
				maps[n++] = map;
				if (n == ARRAY_SIZE(maps))
					break;
			}
		}
		spin_unlock(&fl->lock);

		for (i = 0; i < n; i++) {
			err = 0;
			fastrpc_map_put(maps[i]);
		}
		if (n < ARRAY_SIZE(maps))
			break;
	} while (1);
	dma_buf_put(buf);
unlock:
	mutex_unlock(&fl->mutex);
	return err;
}

static long fastrpc_legacy_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct fastrpc_user *fl = file->private_data;

	if (cmd == FASTRPC_LEGACY_IOCTL_GETINFO)
		return fastrpc_legacy_getinfo(fl, (u32 __user *)arg);
	if (cmd == FASTRPC_LEGACY_IOCTL_SETMODE)
		return fastrpc_legacy_setmode(fl, arg);
	if (cmd == FASTRPC_LEGACY_IOCTL_CONTROL)
		return fastrpc_legacy_control(fl, (void __user *)arg);
	if (cmd == FASTRPC_LEGACY_IOCTL_GET_DSP_INFO)
		return fastrpc_legacy_get_dsp_info(fl, (void __user *)arg);

	switch (_IOC_NR(cmd)) {
	case FASTRPC_LEGACY_INVOKE:
	case FASTRPC_LEGACY_INVOKE_FD:
	case FASTRPC_LEGACY_INVOKE_ATTRS:
	case FASTRPC_LEGACY_INVOKE_CRC:
		return fastrpc_legacy_invoke(fl, cmd, (void __user *)arg);
	case _IOC_NR(FASTRPC_LEGACY_IOCTL_MMAP):
	case _IOC_NR(FASTRPC_LEGACY_IOCTL_MMAP_64):
		return fastrpc_legacy_mmap_ioctl(fl, cmd, (void __user *)arg);
	case _IOC_NR(FASTRPC_LEGACY_IOCTL_MUNMAP):
	case _IOC_NR(FASTRPC_LEGACY_IOCTL_MUNMAP_64):
		return fastrpc_legacy_munmap_ioctl(fl, cmd, (void __user *)arg);
	case _IOC_NR(FASTRPC_LEGACY_IOCTL_MUNMAP_FD):
		return fastrpc_legacy_munmap_fd(fl, cmd, (void __user *)arg);
	case _IOC_NR(FASTRPC_LEGACY_IOCTL_GETPERF):
		return fastrpc_legacy_getperf(fl, cmd, (void __user *)arg);
	default:
		return fastrpc_legacy_init_process(fl, cmd, (void __user *)arg);
	}
}

static const struct file_operations fastrpc_legacy_fops = {
	.owner = THIS_MODULE,
	.open = fastrpc_legacy_open,
	.release = fastrpc_legacy_release,
	.unlocked_ioctl = fastrpc_legacy_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct fastrpc_device fastrpc_legacy_devices[] = {
	{
		.miscdev = {
			.minor = MISC_DYNAMIC_MINOR,
			.name = "adsprpc-smd",
			.fops = &fastrpc_legacy_fops,
		},
	}, {
		.secure = true,
		.miscdev = {
			.minor = MISC_DYNAMIC_MINOR,
			.name = "adsprpc-smd-secure",
			.fops = &fastrpc_legacy_fops,
		},
	},
};

static int fastrpc_cb_probe(struct platform_device *pdev)
{
	struct fastrpc_channel_ctx *cctx;
	struct fastrpc_session_ctx *sess;
	struct device *dev = &pdev->dev;
	struct iommu_domain *domain;
	int i, sessions = 0;
	unsigned long flags;
	u32 dma_bits;
	u64 sid = 0;
	int rc;

	cctx = dev_get_drvdata(dev->parent);
	if (!cctx)
		return -EINVAL;

	of_property_read_u32(dev->of_node, "qcom,nsessions", &sessions);
	if (of_property_read_reg(dev->of_node, 0, &sid, NULL))
		dev_info(dev, "FastRPC Session ID not specified in DT\n");
	if (sid > INT_MAX)
		return -EINVAL;

	dma_bits = cctx->soc_data->dma_addr_bits_default;
	if (cctx->domain_id == CDSP_DOMAIN_ID)
		dma_bits = cctx->soc_data->dma_addr_bits_cdsp;

	domain = iommu_get_domain_for_dev(dev);
	if (cctx->soc_data->iova_has_sid) {
		if (!sid || sid >= BIT(dma_bits - cctx->soc_data->sid_pos) ||
		    !domain || !iommu_is_dma_domain(domain))
			return -EINVAL;
		rc = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(dma_bits));
	} else {
		rc = dma_set_mask(dev, DMA_BIT_MASK(dma_bits));
	}
	if (rc) {
		dev_err(dev, "%u-bit DMA enable failed\n", dma_bits);
		return rc;
	}

	spin_lock_irqsave(&cctx->lock, flags);
	if (cctx->sesscount >= FASTRPC_MAX_SESSIONS) {
		spin_unlock_irqrestore(&cctx->lock, flags);
		dev_err(&pdev->dev, "too many sessions\n");
		return -ENOSPC;
	}
	sess = &cctx->session[cctx->sesscount++];
	sess->used = false;
	sess->valid = true;
	sess->dev = dev;
	dev_set_drvdata(dev, sess);
	sess->sid = sid;
	sess->iommu_mapped = domain && iommu_is_dma_domain(domain);

	if (sessions > 0) {
		struct fastrpc_session_ctx *dup_sess;

		for (i = 1; i < sessions; i++) {
			if (cctx->sesscount >= FASTRPC_MAX_SESSIONS)
				break;
			dup_sess = &cctx->session[cctx->sesscount++];
			memcpy(dup_sess, sess, sizeof(*dup_sess));
		}
	}
	spin_unlock_irqrestore(&cctx->lock, flags);

	return 0;
}

static void fastrpc_cb_remove(struct platform_device *pdev)
{
	struct fastrpc_channel_ctx *cctx = dev_get_drvdata(pdev->dev.parent);
	struct fastrpc_session_ctx *sess = dev_get_drvdata(&pdev->dev);
	unsigned long flags;
	int i;

	spin_lock_irqsave(&cctx->lock, flags);
	for (i = 0; i < FASTRPC_MAX_SESSIONS; i++) {
		if (cctx->session[i].valid && cctx->session[i].sid == sess->sid) {
			cctx->session[i].valid = false;
			cctx->sesscount--;
		}
	}
	spin_unlock_irqrestore(&cctx->lock, flags);
}

static const struct of_device_id fastrpc_match_table[] = {
	{ .compatible = "qcom,fastrpc-compute-cb" },
	{ .compatible = "" }
};

static struct platform_driver fastrpc_cb_driver = {
	.probe = fastrpc_cb_probe,
	.remove = fastrpc_cb_remove,
	.driver = {
		.name = "qcom,fastrpc-cb",
		.of_match_table = fastrpc_match_table,
		.suppress_bind_attrs = true,
	},
};

static int fastrpc_device_register(struct device *dev, struct fastrpc_channel_ctx *cctx,
				   bool is_secured, const char *domain)
{
	struct fastrpc_device *fdev;
	int err;

	fdev = devm_kzalloc(dev, sizeof(*fdev), GFP_KERNEL);
	if (!fdev)
		return -ENOMEM;

	fdev->secure = is_secured;
	fdev->cctx = cctx;
	fdev->miscdev.minor = MISC_DYNAMIC_MINOR;
	fdev->miscdev.fops = &fastrpc_fops;
	fdev->miscdev.name = devm_kasprintf(dev, GFP_KERNEL, "fastrpc-%s%s",
					    domain, is_secured ? "-secure" : "");
	if (!fdev->miscdev.name)
		return -ENOMEM;

	err = misc_register(&fdev->miscdev);
	if (!err) {
		if (is_secured)
			cctx->secure_fdevice = fdev;
		else
			cctx->fdevice = fdev;
	}

	return err;
}

static int fastrpc_get_domain_id(const char *domain)
{
	if (!strncmp(domain, "adsp", 4))
		return ADSP_DOMAIN_ID;
	else if (!strncmp(domain, "cdsp", 4))
		return CDSP_DOMAIN_ID;
	else if (!strncmp(domain, "mdsp", 4))
		return MDSP_DOMAIN_ID;
	else if (!strncmp(domain, "sdsp", 4))
		return SDSP_DOMAIN_ID;
	else if (!strncmp(domain, "gdsp", 4))
		return GDSP_DOMAIN_ID;

	return -EINVAL;
}

static const struct fastrpc_soc_data kaanapali_soc_data = {
	.sid_pos = 56,
	.dma_addr_bits_cdsp = 34,
	.dma_addr_bits_default = 32,
};

static const struct fastrpc_soc_data default_soc_data = {
	.sid_pos = 32,
	.dma_addr_bits_cdsp = 32,
	.dma_addr_bits_default = 32,
};

static const struct fastrpc_soc_data sm8150_sdsp_soc_data = {
	.sid_pos = 32,
	.dma_addr_bits_default = 34,
	.iova_has_sid = true,
};

static u64 fastrpc_vmids_mask(const struct qcom_scm_vmperm *vmperms, int vmcount)
{
	u64 mask = 0;
	int i;

	for (i = 0; i < vmcount; i++)
		mask |= BIT_ULL(vmperms[i].vmid);

	return mask;
}

static bool fastrpc_remote_heap_shared(u32 domain_id, u64 vmids)
{
	u64 owned = BIT_ULL(QCOM_SCM_VMID_HLOS);

	if (domain_id == ADSP_DOMAIN_ID)
		owned |= BIT_ULL(QCOM_SCM_VMID_ADSP_Q6);
	else if (domain_id == SDSP_DOMAIN_ID)
		owned |= BIT_ULL(QCOM_SCM_VMID_SSC_Q6);
	else
		return false;

	return (vmids & ~owned) != 0;
}

static int fastrpc_init_reserved_mem(struct fastrpc_channel_ctx *cctx,
				     struct device *rdev, u32 domain_id)
{
	struct fastrpc_remote_heap_state *state;
	struct resource res;
	u64 size, dst_perms, src_perms;
	int err;

	/* Only SDSP and ADSP domains use a reserved remote heap region */
	if (domain_id != SDSP_DOMAIN_ID && domain_id != ADSP_DOMAIN_ID)
		return 0;

	err = of_reserved_mem_region_to_resource(rdev->of_node, 0, &res);
	if (err) {
		/*
		 * The reserved-memory region is optional at probe time. For
		 * the Audio PD (ADSP) domain its absence is validated later in
		 * fastrpc_init_create_static_process(), so keep probing here.
		 */
		return 0;
	}

	size = resource_size(&res);

	/*
	 * Audio PD (ADSP) is a static PD: cache the region so its lifetime
	 * is tied to the rpmsg channel instead of being controlled by
	 * userspace.
	 */
	if (domain_id == ADSP_DOMAIN_ID) {
		cctx->remote_heap_addr = res.start;
		cctx->remote_heap_size = size;
	}

	if (!cctx->vmcount)
		return 0;

	dst_perms = fastrpc_vmids_mask(cctx->vmperms, cctx->vmcount);

	guard(mutex)(&fastrpc_remote_heap_lock);
	state = &fastrpc_remote_heaps[domain_id];
	if (state->assigned && state->addr == res.start &&
	    state->size == size && state->vmids == dst_perms)
		return 0;

	src_perms = (state->assigned && state->addr == res.start &&
		     state->size == size) ?
		    state->vmids : BIT_ULL(QCOM_SCM_VMID_HLOS);
	err = qcom_scm_assign_mem(res.start, size, &src_perms,
				  cctx->vmperms, cctx->vmcount);
	if (err)
		return err;

	state->addr = res.start;
	state->size = size;
	state->vmids = dst_perms;
	state->assigned = true;
	return 0;
}

static int fastrpc_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct device *rdev = &rpdev->dev;
	struct fastrpc_channel_ctx *data;
	int i, err, domain_id = -1, vmcount;
	unsigned long flags;
	const char *domain;
	bool secure_dsp;
	unsigned int vmids[FASTRPC_MAX_VMIDS];
	const struct fastrpc_soc_data *soc_data;

	soc_data = device_get_match_data(rdev);

	err = of_property_read_string(rdev->of_node, "label", &domain);
	if (err) {
		dev_info(rdev, "FastRPC Domain not specified in DT\n");
		return err;
	}

	domain_id = fastrpc_get_domain_id(domain);

	if (domain_id < 0) {
		dev_info(rdev, "FastRPC Domain %s not supported\n", domain);
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_ARCH_QCOM) && fastrpc_legacy_enabled &&
	    domain_id == CDSP_DOMAIN_ID) {
		err = oneplus_sm8150_select_iommus(rdev->of_node);
		if (err < 0)
			return dev_err_probe(rdev, err, "cannot select CDSP stream IDs\n");
	}

	vmcount = of_property_read_variable_u32_array(rdev->of_node,
				"qcom,vmids", &vmids[0], 0, FASTRPC_MAX_VMIDS);
	if (vmcount < 0)
		vmcount = 0;
	else if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	/* Reserved memory setup checks the coherent mask of the RPMsg device. */
	err = dma_coerce_mask_and_coherent(rdev, DMA_BIT_MASK(32));
	if (err)
		return err;

	if (of_property_present(rdev->of_node, "memory-region")) {
		err = devm_of_reserved_mem_device_init(rdev);
		if (err)
			dev_warn(rdev, "cannot attach reserved DMA memory: %pe\n",
				 ERR_PTR(err));
	}

	data = kzalloc_obj(*data);
	if (!data)
		return -ENOMEM;

	err = init_srcu_struct(&data->rpmsg_srcu);
	if (err) {
		kfree(data);
		return err;
	}

	if (vmcount) {
		data->vmcount = vmcount;
		for (i = 0; i < data->vmcount; i++) {
			data->vmperms[i].vmid = vmids[i];
			data->vmperms[i].perm = QCOM_SCM_PERM_RWX;
		}
	}

	secure_dsp = !(of_property_read_bool(rdev->of_node, "qcom,non-secure-domain"));
	data->secure = secure_dsp;
	data->soc_data = soc_data;

	kref_init(&data->refcount);
	spin_lock_init(&data->lock);
	mutex_init(&data->attr_lock);
	mutex_init(&data->audio_lock);
	INIT_LIST_HEAD(&data->orphaned_users);
	data->domain_id = domain_id;
	data->dev = get_device(rdev);
	/* The RPMsg core destroys its endpoint before releasing devres. */
	err = devm_add_action_or_reset(rdev, fastrpc_channel_ctx_put_devres, data);
	if (err)
		return err;

	switch (domain_id) {
	case ADSP_DOMAIN_ID:
	case MDSP_DOMAIN_ID:
	case SDSP_DOMAIN_ID:
		/* Unsigned PD offloading is only supported on CDSP and GDSP */
		data->unsigned_support = false;
		err = fastrpc_device_register(rdev, data, secure_dsp, domain);
		if (err)
			return err;
		break;
	case CDSP_DOMAIN_ID:
	case GDSP_DOMAIN_ID:
		data->unsigned_support = true;
		/* Create both device nodes so that we can allow both Signed and Unsigned PD */
		err = fastrpc_device_register(rdev, data, true, domain);
		if (err)
			return err;

		err = fastrpc_device_register(rdev, data, false, domain);
		if (err)
			goto err_deregister_fdev;
		break;
	default:
		return -EINVAL;
	}

	dev_set_drvdata(&rpdev->dev, data);

	err = of_platform_populate(rdev->of_node, NULL, NULL, rdev);
	if (err)
		goto err_depopulate;
	err = fastrpc_init_reserved_mem(data, rdev, domain_id);
	if (err)
		goto err_depopulate;

	spin_lock_irqsave(&data->lock, flags);
	WRITE_ONCE(data->rpdev, rpdev);
	spin_unlock_irqrestore(&data->lock, flags);
	if (fastrpc_legacy_enabled && domain_id < ARRAY_SIZE(fastrpc_legacy_channels)) {
		mutex_lock(&fastrpc_legacy_lock);
		fastrpc_legacy_channels[domain_id] = data;
		mutex_unlock(&fastrpc_legacy_lock);
	}

	return 0;

err_depopulate:
	of_platform_depopulate(rdev);
err_deregister_fdev:
	if (data->fdevice)
		misc_deregister(&data->fdevice->miscdev);
	if (data->secure_fdevice)
		misc_deregister(&data->secure_fdevice->miscdev);

	return err;
}

static void fastrpc_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct fastrpc_channel_ctx *cctx = dev_get_drvdata(&rpdev->dev);
	struct fastrpc_invoke_ctx *ctx;
	struct fastrpc_user *fl, *next;
	unsigned long flags, slot;
	LIST_HEAD(orphaned_users);

	if (fastrpc_legacy_enabled && cctx->domain_id < ARRAY_SIZE(fastrpc_legacy_channels)) {
		mutex_lock(&fastrpc_legacy_lock);
		if (fastrpc_legacy_channels[cctx->domain_id] == cctx)
			fastrpc_legacy_channels[cctx->domain_id] = NULL;
		mutex_unlock(&fastrpc_legacy_lock);
	}

	/* No invocations past this point */
	spin_lock_irqsave(&cctx->lock, flags);
	WRITE_ONCE(cctx->rpdev, NULL);
	spin_unlock_irqrestore(&cctx->lock, flags);

	synchronize_srcu(&cctx->rpmsg_srcu);

	spin_lock_irqsave(&cctx->lock, flags);
	list_splice_init(&cctx->orphaned_users, &orphaned_users);
	for_each_set_bit(slot, cctx->ctx_bitmap, FASTRPC_CTX_MAX) {
		ctx = cctx->ctx_table[slot];
		if (ctx)
			fastrpc_complete_invoke(ctx, -EPIPE);
	}
	spin_unlock_irqrestore(&cctx->lock, flags);
	list_for_each_entry_safe(fl, next, &orphaned_users, orphan) {
		list_del(&fl->orphan);
		fastrpc_user_put(fl);
	}

	if (cctx->fdevice)
		misc_deregister(&cctx->fdevice->miscdev);

	if (cctx->secure_fdevice)
		misc_deregister(&cctx->secure_fdevice->miscdev);

	if (cctx->remote_heap_size && cctx->vmcount) {
		u64 src_perms = fastrpc_vmids_mask(cctx->vmperms, cctx->vmcount);
		struct fastrpc_remote_heap_state *state;
		struct qcom_scm_vmperm dst_perms;
		int err;

		scoped_guard(mutex, &fastrpc_remote_heap_lock) {
			state = &fastrpc_remote_heaps[cctx->domain_id];
			if (!fastrpc_remote_heap_shared(cctx->domain_id, src_perms)) {
				dst_perms.vmid = QCOM_SCM_VMID_HLOS;
				dst_perms.perm = QCOM_SCM_PERM_RWX;

				err = qcom_scm_assign_mem(cctx->remote_heap_addr,
							  cctx->remote_heap_size,
							  &src_perms, &dst_perms, 1);
				if (err)
					dev_err(&rpdev->dev,
						"Failed to assign memory back to HLOS: addr %pa size %#llx err %d\n",
						&cctx->remote_heap_addr,
						cctx->remote_heap_size, err);
				else if (state->addr == cctx->remote_heap_addr &&
					 state->size == cctx->remote_heap_size)
					state->assigned = false;
			}
		}
	}

	of_platform_depopulate(&rpdev->dev);
}

static int fastrpc_rpmsg_callback(struct rpmsg_device *rpdev, void *data,
				  int len, void *priv, u32 addr)
{
	struct fastrpc_channel_ctx *cctx = dev_get_drvdata(&rpdev->dev);
	struct fastrpc_invoke_rsp *rsp = data;
	struct fastrpc_invoke_ctx *ctx;
	unsigned long flags;
	unsigned int slot;
	int ret = 0;

	if (len < sizeof(*rsp))
		return -EINVAL;

	if (!cctx)
		return -ENODEV;

	/*
	 * A PD exit notification from the DSP PD notification framework carries
	 * this sentinel rather than a real context. Drop it: a real context has
	 * the PD id in bits 7:0 and can never collide with this value.
	 */
	if (rsp->ctx == FASTRPC_DSP_PD_NOTIFY_CTX)
		return 0;

	BUILD_BUG_ON(FIELD_MAX(FASTRPC_CTXID_MASK) + 1 != FASTRPC_CTX_MAX);
	slot = FIELD_GET(FASTRPC_CTXID_MASK, rsp->ctx);

	spin_lock_irqsave(&cctx->lock, flags);
	ctx = cctx->ctx_table[slot];

	if (!ctx) {
		ret = -ENOENT;
		goto unlock;
	}

	/*
	 * Validate the sequence number embedded in the upper bits of the
	 * context ID.  Under high concurrency a context slot can be recycled
	 * for a new request before a late (or duplicate) glink COMPLETE
	 * response for the previous request arrives.  Without this check the
	 * driver would call complete() on the wrong context, waking a thread
	 * whose buffers are still being accessed by the DSP.
	 */
	if (FIELD_GET(FASTRPC_CTXID_SEQ_MASK, rsp->ctx) !=
	    FIELD_GET(FASTRPC_CTXID_SEQ_MASK, ctx->ctxid)) {
		dev_dbg(&rpdev->dev,
			"Stale glink response ctx 0x%llx (expected seq 0x%llx), dropping\n",
			rsp->ctx,
			FIELD_GET(FASTRPC_CTXID_SEQ_MASK, ctx->ctxid));
		goto unlock;
	}

	fastrpc_complete_invoke(ctx, rsp->retval);

unlock:
	spin_unlock_irqrestore(&cctx->lock, flags);
	return ret;
}

static const struct of_device_id fastrpc_rpmsg_of_match[] = {
	{ .compatible = "qcom,kaanapali-fastrpc", .data = &kaanapali_soc_data },
	{ .compatible = "qcom,sm8150-sdsp-fastrpc", .data = &sm8150_sdsp_soc_data },
	{ .compatible = "qcom,fastrpc", .data = &default_soc_data },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, fastrpc_rpmsg_of_match);

static struct rpmsg_driver fastrpc_driver = {
	.probe = fastrpc_rpmsg_probe,
	.remove = fastrpc_rpmsg_remove,
	.callback = fastrpc_rpmsg_callback,
	.drv = {
		.name = "qcom,fastrpc",
		.of_match_table = fastrpc_rpmsg_of_match,
	},
};

static int fastrpc_init(void)
{
	int ret, i = 0;

	fastrpc_ctx_cache = KMEM_CACHE(fastrpc_invoke_ctx, 0);
	if (!fastrpc_ctx_cache)
		return -ENOMEM;

	fastrpc_workqueue = alloc_workqueue("fastrpc", WQ_UNBOUND, 0);
	if (!fastrpc_workqueue) {
		kmem_cache_destroy(fastrpc_ctx_cache);
		return -ENOMEM;
	}

	fastrpc_legacy_enabled = oneplus_sm8150_machine();
	if (fastrpc_legacy_enabled) {
		for (; i < ARRAY_SIZE(fastrpc_legacy_devices); i++) {
			ret = misc_register(&fastrpc_legacy_devices[i].miscdev);
			if (ret)
				goto err_legacy;
		}
	}

	ret = platform_driver_register(&fastrpc_cb_driver);
	if (ret < 0) {
		pr_err("fastrpc: failed to register cb driver\n");
		goto err_legacy;
	}

	ret = register_rpmsg_driver(&fastrpc_driver);
	if (ret < 0) {
		pr_err("fastrpc: failed to register rpmsg driver\n");
		platform_driver_unregister(&fastrpc_cb_driver);
		goto err_legacy;
	}

	return 0;

err_legacy:
	while (i--)
		misc_deregister(&fastrpc_legacy_devices[i].miscdev);
	destroy_workqueue(fastrpc_workqueue);
	kmem_cache_destroy(fastrpc_ctx_cache);
	return ret;
}
module_init(fastrpc_init);

static void fastrpc_exit(void)
{
	int i;

	unregister_rpmsg_driver(&fastrpc_driver);
	destroy_workqueue(fastrpc_workqueue);
	kmem_cache_destroy(fastrpc_ctx_cache);
	platform_driver_unregister(&fastrpc_cb_driver);
	if (fastrpc_legacy_enabled) {
		for (i = 0; i < ARRAY_SIZE(fastrpc_legacy_devices); i++)
			misc_deregister(&fastrpc_legacy_devices[i].miscdev);
	}
}
module_exit(fastrpc_exit);

MODULE_DESCRIPTION("Qualcomm FastRPC");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("DMA_BUF");
