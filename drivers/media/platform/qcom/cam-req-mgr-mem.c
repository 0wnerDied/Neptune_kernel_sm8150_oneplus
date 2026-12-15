// SPDX-License-Identifier: GPL-2.0-only
/*
 * DMA-BUF ownership for the Qualcomm SM8150 CamX memory ABI.
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/genalloc.h>
#include <linux/iommu.h>
#include <linux/iosys-map.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/rcupdate.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

#include <uapi/linux/qcom-cam-req-mgr.h>

#include "cam-req-mgr-mem.h"

#define CAM_MEM_SLOT_LIMIT	1023
#define CAM_MEM_SLOT_MASK	GENMASK(14, 0)
#define CAM_MEM_FD_SHIFT	16
#define CAM_MEM_FD_MAX		GENMASK(15, 0)

#define CAM_MEM_KNOWN_FLAGS	GENMASK(12, 0)
#define CAM_MEM_UNSUPPORTED	CAM_MEM_FLAG_PROTECTED_MODE

struct cam_crm_attachment {
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct gen_pool *shared;
	dma_addr_t iova;
	int token;
};

struct cam_crm_buffer {
	struct kref ref;
	struct rcu_head rcu;
	struct dma_buf *dmabuf;
	struct iosys_map cpu_map;
	size_t len;
	enum dma_data_direction direction;
	u32 handle;
	unsigned int nattach;
	bool cdm_source;
	unsigned int capacity;
	struct cam_crm_attachment attachments[] __counted_by(capacity);
};

struct cam_crm_memory {
	/* Serialize buffer handles and publication of the output fd. */
	struct mutex lock;
	struct xarray buffers;
	struct dma_heap *cached;
	struct dma_heap *uncached;
	u32 next_slot;
	unsigned int ncontexts;
	struct cam_crm_context contexts[] __counted_by(ncontexts);
};

static bool cam_crm_dma_translated(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);

	return domain && iommu_is_dma_domain(domain);
}

/*
 * The producer provides the same DMA devices that consume these buffers.
 * It must keep their DMA domains attached until the last buffer is put.
 */
struct cam_crm_memory *
cam_crm_mem_open(const struct cam_crm_context *contexts, unsigned int count)
{
	struct cam_crm_memory *mem;
	unsigned int i, j;

	if (!count || count > CAM_MEM_MMU_MAX_HANDLE)
		return ERR_PTR(-ENODEV);

	for (i = 0; i < count; i++) {
		if (!contexts[i].dev || !cam_crm_dma_translated(contexts[i].dev))
			return ERR_PTR(-ENODEV);
		for (j = 0; j < i; j++)
			if (contexts[j].token == contexts[i].token)
				return ERR_PTR(-EINVAL);
	}

	mem = kzalloc_flex(*mem, contexts, count);
	if (!mem)
		return ERR_PTR(-ENOMEM);

	mem->cached = dma_heap_find("system");
	mem->uncached = dma_heap_find("system-uncached");
	if (!mem->cached || !mem->uncached) {
		if (mem->uncached)
			dma_heap_put(mem->uncached);
		if (mem->cached)
			dma_heap_put(mem->cached);
		kfree(mem);
		return ERR_PTR(-EPROBE_DEFER);
	}

	mutex_init(&mem->lock);
	xa_init_flags(&mem->buffers, XA_FLAGS_ALLOC1);
	mem->ncontexts = count;
	for (i = 0; i < count; i++) {
		mem->contexts[i] = contexts[i];
		mem->contexts[i].dev = get_device(contexts[i].dev);
	}

	return mem;
}

static void cam_crm_mem_free(struct kref *ref)
{
	struct cam_crm_buffer *buffer = container_of(ref, typeof(*buffer), ref);
	unsigned int i;

	if (iosys_map_is_set(&buffer->cpu_map))
		dma_buf_vunmap_unlocked(buffer->dmabuf, &buffer->cpu_map);

	for (i = 0; i < buffer->nattach; i++) {
		const struct cam_crm_attachment *map = &buffer->attachments[i];
		struct device *dev = map->attach->dev;

		if (map->shared) {
			size_t len = buffer->dmabuf->size;

			iommu_unmap(iommu_get_domain_for_dev(dev), map->iova, len);
			gen_pool_free(map->shared, map->iova, len);
		}
		dma_buf_unmap_attachment_unlocked(map->attach, map->sgt,
						  buffer->direction);
		dma_buf_detach(buffer->dmabuf, map->attach);
		put_device(dev);
	}

	dma_buf_put(buffer->dmabuf);
	kfree_rcu(buffer, rcu);
}

void cam_crm_mem_put(struct cam_crm_buffer *buffer)
{
	if (buffer)
		kref_put(&buffer->ref, cam_crm_mem_free);
}

void cam_crm_mem_close(struct cam_crm_memory *mem)
{
	struct cam_crm_buffer *buffer;
	unsigned long idx;
	unsigned int i;

	xa_for_each(&mem->buffers, idx, buffer) {
		xa_erase(&mem->buffers, idx);
		cam_crm_mem_put(buffer);
	}
	xa_destroy(&mem->buffers);

	for (i = 0; i < mem->ncontexts; i++)
		put_device(mem->contexts[i].dev);

	dma_heap_put(mem->uncached);
	dma_heap_put(mem->cached);
	kfree(mem);
}

static struct cam_crm_buffer *cam_crm_lookup(struct cam_crm_memory *mem,
					     u32 handle)
{
	struct cam_crm_buffer *buffer;

	buffer = xa_load(&mem->buffers, handle & CAM_MEM_SLOT_MASK);
	return buffer && buffer->handle == handle ? buffer : NULL;
}

struct cam_crm_buffer *cam_crm_mem_get(struct cam_crm_memory *mem, u32 handle)
{
	struct cam_crm_buffer *buffer;

	guard(rcu)();
	buffer = xa_load(&mem->buffers, handle & CAM_MEM_SLOT_MASK);
	if (!buffer || buffer->handle != handle ||
	    !kref_get_unless_zero(&buffer->ref))
		return NULL;

	return buffer;
}

bool cam_crm_mem_in_range(const struct cam_crm_buffer *buffer, size_t offset, size_t len)
{
	return len && offset < buffer->len && len <= buffer->len - offset;
}

/*
 * Return a subrange of the already attached DMA-BUF. The caller holds a
 * buffer reference until the hardware finishes accessing this range.
 */
int cam_crm_mem_dma_view(const struct cam_crm_buffer *buffer, int token,
			 enum dma_data_direction direction, size_t offset,
			 size_t len, struct cam_crm_dma_view *view)
{
	unsigned int i;

	if (!cam_crm_mem_in_range(buffer, offset, len))
		return -EINVAL;
	if (direction == DMA_NONE ||
	    (buffer->direction != DMA_BIDIRECTIONAL &&
	     direction != buffer->direction))
		return -EACCES;

	for (i = 0; i < buffer->nattach; i++) {
		const struct cam_crm_attachment *map = &buffer->attachments[i];

		if (map->token == token) {
			view->iova = map->iova + offset;
			view->dmabuf = buffer->dmabuf;
			view->dev = map->attach->dev;
			view->sgt = map->sgt;
			view->direction = buffer->direction;
			return 0;
		}
	}

	return -ENOENT;
}

/*
 * CamX can submit the original allocation after importing its DMA-BUF
 * separately for an engine. Pin the matching import until frame completion.
 */
int cam_crm_mem_get_view(struct cam_crm_memory *mem, u32 handle, int token,
			 enum dma_data_direction direction, size_t offset, size_t len,
			 struct cam_crm_buffer **owner, struct cam_crm_dma_view *view)
{
	struct cam_crm_buffer *buffer, *alias;
	unsigned long index;
	int ret;

	guard(mutex)(&mem->lock);
	buffer = cam_crm_lookup(mem, handle);
	if (!buffer)
		return -ENOENT;
	if (!cam_crm_mem_in_range(buffer, offset, len))
		return -EINVAL;

	ret = cam_crm_mem_dma_view(buffer, token, direction, offset, len, view);
	if (ret == -ENOENT || buffer->direction == DMA_NONE) {
		/* The supplied handle may have been imported for a different engine. */
		xa_for_each(&mem->buffers, index, alias) {
			if (alias->dmabuf != buffer->dmabuf || alias == buffer)
				continue;
			if (cam_crm_mem_dma_view(alias, token, direction, offset, len, view))
				continue;
			buffer = alias;
			ret = 0;
			break;
		}
	}
	if (ret)
		return ret;

	kref_get(&buffer->ref);
	*owner = buffer;
	return 0;
}

int cam_crm_mem_get_output(struct cam_crm_memory *mem, u32 handle, int token,
			   size_t offset, size_t len, struct cam_crm_buffer **owner,
			   struct cam_crm_dma_view *view)
{
	return cam_crm_mem_get_view(mem, handle, token, DMA_FROM_DEVICE, offset, len, owner, view);
}

int cam_crm_mem_cpu_begin(const struct cam_crm_buffer *buffer,
			  enum dma_data_direction direction, size_t offset,
			  size_t len, struct iosys_map *view)
{
	int ret;

	if (!iosys_map_is_set(&buffer->cpu_map))
		return -EACCES;
	if (!cam_crm_mem_in_range(buffer, offset, len) || direction == DMA_NONE)
		return -EINVAL;

	ret = dma_buf_begin_cpu_access(buffer->dmabuf, direction);
	if (ret)
		return ret;

	*view = IOSYS_MAP_INIT_OFFSET(&buffer->cpu_map, offset);
	return 0;
}

int cam_crm_mem_cpu_end(const struct cam_crm_buffer *buffer,
			enum dma_data_direction direction)
{
	return dma_buf_end_cpu_access(buffer->dmabuf, direction);
}

/*
 * Snapshot a table for software CDM. The hardware path needs just a
 * device address for the source. Keep its temporary CPU view private to
 * this copy and use the standard mapping for normal kernel commands.
 */
int cam_crm_mem_read_cdm(const struct cam_crm_buffer *buffer, int token,
			 size_t offset, size_t len, void *dst)
{
	struct iosys_map map = IOSYS_MAP_INIT_VADDR(NULL);
	struct cam_crm_dma_view view;
	int ret;

	if (!buffer->cdm_source) {
		ret = cam_crm_mem_cpu_begin(buffer, DMA_FROM_DEVICE, offset, len, &map);
		if (ret)
			return ret;
		iosys_map_memcpy_from(dst, &map, 0, len);
		return cam_crm_mem_cpu_end(buffer, DMA_FROM_DEVICE);
	}

	ret = cam_crm_mem_dma_view(buffer, token, DMA_TO_DEVICE, offset, len, &view);
	if (ret)
		return ret;
	ret = dma_buf_vmap_unlocked(view.dmabuf, &map);
	if (ret)
		return ret;
	ret = dma_buf_begin_cpu_access(view.dmabuf, DMA_FROM_DEVICE);
	if (!ret) {
		iosys_map_memcpy_from(dst, &map, offset, len);
		ret = dma_buf_end_cpu_access(view.dmabuf, DMA_FROM_DEVICE);
	}
	dma_buf_vunmap_unlocked(view.dmabuf, &map);

	return ret;
}

static enum dma_data_direction cam_crm_direction(u32 flags)
{
	if (flags & CAM_MEM_FLAG_HW_READ_ONLY)
		return DMA_TO_DEVICE;
	if (flags & CAM_MEM_FLAG_HW_WRITE_ONLY)
		return DMA_FROM_DEVICE;
	if (flags & CAM_MEM_FLAG_HW_READ_WRITE)
		return DMA_BIDIRECTIONAL;
	return DMA_NONE;
}

static int cam_crm_map_shared(struct device *dev, struct gen_pool *pool,
			      struct sg_table *sgt, size_t len, dma_addr_t *address)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	int prot = IOMMU_READ | IOMMU_WRITE | IOMMU_NOEXEC;
	unsigned long iova;
	ssize_t mapped;

	iova = gen_pool_alloc(pool, len);
	if (!iova)
		return -ENOSPC;

	if (dev_is_dma_coherent(dev))
		prot |= IOMMU_CACHE;

	mapped = iommu_map_sgtable(domain, iova, sgt, prot);
	if (mapped == len) {
		*address = iova;
		return 0;
	}

	if (mapped > 0)
		iommu_unmap(domain, iova, mapped);
	gen_pool_free(pool, iova, len);
	return mapped < 0 ? mapped : -EIO;
}

static int cam_crm_attach(struct cam_crm_buffer *buffer,
			  const struct cam_crm_context *context, bool shared)
{
	struct device *dev = context->dev;
	struct cam_crm_attachment *map;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	dma_addr_t expected, iova;
	size_t covered = 0;
	struct scatterlist *sg;
	unsigned int i;
	int ret;

	if (!cam_crm_dma_translated(dev))
		return -ENODEV;

	attach = dma_buf_attach(buffer->dmabuf, dev);
	if (IS_ERR(attach))
		return PTR_ERR(attach);

	sgt = dma_buf_map_attachment_unlocked(attach, buffer->direction);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}
	if (!sgt->nents || !sgt->sgl) {
		ret = -ERANGE;
		goto unmap;
	}

	/*
	 * CamX packets use an IOVA plus a byte offset. Validate a single
	 * contiguous IOVA even when the DMA API returns multiple segments.
	 */
	expected = sg_dma_address(sgt->sgl);
	for_each_sgtable_dma_sg(sgt, sg, i) {
		size_t len = sg_dma_len(sg);

		if (sg_dma_address(sg) != expected ||
		    check_add_overflow(expected, len, &expected) ||
		    check_add_overflow(covered, len, &covered)) {
			ret = -ERANGE;
			goto unmap;
		}
	}

	if (covered < buffer->dmabuf->size || expected - 1 > dma_get_mask(dev)) {
		ret = -ERANGE;
		goto unmap;
	}

	iova = sg_dma_address(sgt->sgl);
	if (shared) {
		/* Keep the DMA attachment for cache synchronization of the alias. */
		ret = cam_crm_map_shared(dev, context->shared, sgt,
					 buffer->dmabuf->size, &iova);
		if (ret)
			goto unmap;
	}

	get_device(dev);
	map = &buffer->attachments[buffer->nattach++];
	map->attach = attach;
	map->sgt = sgt;
	map->iova = iova;
	map->shared = shared ? context->shared : NULL;
	map->token = context->token;
	return 0;

unmap:
	dma_buf_unmap_attachment_unlocked(attach, sgt, buffer->direction);
detach:
	dma_buf_detach(buffer->dmabuf, attach);

	return ret;
}

static struct cam_crm_buffer *
cam_crm_import(struct cam_crm_memory *mem, struct dma_buf *dmabuf, size_t len,
	       u32 flags, const s32 *tokens, u32 count)
{
	const struct cam_crm_context *contexts[CAM_MEM_MMU_MAX_HANDLE];
	enum dma_data_direction direction = cam_crm_direction(flags);
	struct cam_crm_buffer *buffer;
	bool needs_dma = direction != DMA_NONE;
	bool shared = flags & CAM_MEM_FLAG_HW_SHARED_ACCESS;
	unsigned int i, j;
	int ret;

	if (count > mem->ncontexts || flags & ~CAM_MEM_KNOWN_FLAGS ||
	    !!count != needs_dma)
		return ERR_PTR(-EINVAL);
	if (flags & CAM_MEM_UNSUPPORTED)
		return ERR_PTR(-EOPNOTSUPP);

	for (i = 0; i < count; i++) {
		for (j = 0; j < mem->ncontexts; j++)
			if (mem->contexts[j].token == tokens[i])
				break;
		if (j == mem->ncontexts)
			return ERR_PTR(-ENOENT);
		contexts[i] = &mem->contexts[j];
		for (j = 0; j < i; j++)
			if (contexts[j] == contexts[i])
				return ERR_PTR(-EINVAL);
	}

	if (shared && (count != 1 || direction != DMA_BIDIRECTIONAL ||
		       !contexts[0]->shared))
		return ERR_PTR(-EINVAL);

	buffer = kzalloc_flex(*buffer, attachments, count);
	if (!buffer)
		return ERR_PTR(-ENOMEM);

	kref_init(&buffer->ref);
	get_dma_buf(dmabuf);
	buffer->dmabuf = dmabuf;
	buffer->len = len;
	buffer->direction = direction;
	buffer->capacity = count;

	for (i = 0; i < count; i++) {
		ret = cam_crm_attach(buffer, contexts[i], shared);
		if (ret)
			goto free_buffer;
	}
	/* The A5 configuration also needs a host snapshot on shared allocations. */
	if (shared || (flags & CAM_MEM_FLAG_KMD_ACCESS)) {
		ret = dma_buf_vmap_unlocked(dmabuf, &buffer->cpu_map);
		if (ret)
			goto free_buffer;
	}

	return buffer;

free_buffer:
	cam_crm_mem_put(buffer);
	return ERR_PTR(ret);
}

static int cam_crm_reserve_slot(struct cam_crm_memory *mem,
				struct cam_crm_buffer *buffer, int fd, u32 *slot)
{
	int ret;

	ret = xa_alloc_cyclic(&mem->buffers, slot, XA_ZERO_ENTRY,
			      XA_LIMIT(1, CAM_MEM_SLOT_LIMIT), &mem->next_slot,
			      GFP_KERNEL_ACCOUNT);
	if (ret < 0)
		return ret == -EBUSY ? -ENOMEM : ret;

	buffer->handle = (u32)fd << CAM_MEM_FD_SHIFT | *slot;

	return 0;
}

static int cam_crm_alloc(struct cam_crm_memory *mem, void __user *arg)
{
	struct cam_mem_mgr_alloc_cmd cmd;
	struct cam_crm_buffer *buffer;
	struct dma_heap *heap;
	struct dma_buf *dmabuf;
	u32 slot;
	int fd, ret;

	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (!cmd.len || cmd.len > SIZE_MAX - (PAGE_SIZE - 1))
		return -EINVAL;
	if (cmd.flags & CAM_MEM_UNSUPPORTED)
		return -EOPNOTSUPP;

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0)
		return fd;
	if (fd > CAM_MEM_FD_MAX) {
		ret = -EMFILE;
		goto put_fd;
	}

	/* The legacy ION allocator rounded len to pages and ignored align. */
	heap = cmd.flags & CAM_MEM_FLAG_CACHE ? mem->cached : mem->uncached;
	dmabuf = dma_heap_buffer_alloc(heap, cmd.len, O_RDWR, 0);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		goto put_fd;
	}

	buffer = cam_crm_import(mem, dmabuf, cmd.len, cmd.flags, cmd.mmu_hdls,
				cmd.num_hdl);
	if (IS_ERR(buffer)) {
		ret = PTR_ERR(buffer);
		goto put_dmabuf;
	}

	/* Only CRM-owned command allocations may feed software CDM. */
	buffer->cdm_source = cmd.num_hdl == 1 &&
		(cmd.flags & ~CAM_MEM_FLAG_CACHE) == (CAM_MEM_FLAG_CMD_BUF_TYPE |
						      CAM_MEM_FLAG_UMD_ACCESS |
						      CAM_MEM_FLAG_HW_READ_WRITE);

	mutex_lock(&mem->lock);
	ret = cam_crm_reserve_slot(mem, buffer, fd, &slot);
	if (!ret) {
		cmd.out.buf_handle = buffer->handle;
		cmd.out.fd = fd;
		cmd.out.vaddr = 0;
		if (copy_to_user(arg, &cmd, sizeof(cmd))) {
			xa_erase(&mem->buffers, slot);
			ret = -EFAULT;
		} else {
			xa_store(&mem->buffers, slot, buffer, GFP_KERNEL_ACCOUNT);
			dma_buf_fd_install(dmabuf, fd);
		}
	}
	mutex_unlock(&mem->lock);
	if (!ret)
		return 0;

	cam_crm_mem_put(buffer);
put_dmabuf:
	dma_buf_put(dmabuf);
put_fd:
	put_unused_fd(fd);

	return ret;
}

static int cam_crm_map(struct cam_crm_memory *mem, void __user *arg)
{
	struct cam_mem_mgr_map_cmd cmd;
	struct cam_crm_buffer *buffer;
	struct dma_buf *dmabuf;
	u32 slot;
	int ret;

	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.fd < 0 || cmd.fd > CAM_MEM_FD_MAX || !cmd.flags)
		return -EINVAL;
	if (cmd.flags & CAM_MEM_UNSUPPORTED)
		return -EOPNOTSUPP;
	if (cmd.flags & CAM_MEM_FLAG_HW_SHARED_ACCESS)
		return -EINVAL;

	dmabuf = dma_buf_get(cmd.fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	buffer = cam_crm_import(mem, dmabuf, dmabuf->size, cmd.flags, cmd.mmu_hdls,
				cmd.num_hdl);
	dma_buf_put(dmabuf);
	if (IS_ERR(buffer))
		return PTR_ERR(buffer);

	mutex_lock(&mem->lock);
	ret = cam_crm_reserve_slot(mem, buffer, cmd.fd, &slot);
	if (!ret) {
		cmd.out = (struct cam_mem_map_out_params) {
			.buf_handle = buffer->handle,
		};
		if (copy_to_user(arg, &cmd, sizeof(cmd))) {
			xa_erase(&mem->buffers, slot);
			ret = -EFAULT;
		} else {
			xa_store(&mem->buffers, slot, buffer, GFP_KERNEL_ACCOUNT);
		}
	}
	mutex_unlock(&mem->lock);
	if (ret)
		cam_crm_mem_put(buffer);

	return ret;
}

static int cam_crm_release(struct cam_crm_memory *mem, void __user *arg)
{
	struct cam_mem_mgr_release_cmd cmd;
	struct cam_crm_buffer *buffer;

	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;

	mutex_lock(&mem->lock);
	buffer = cam_crm_lookup(mem, cmd.buf_handle);
	if (buffer)
		xa_erase(&mem->buffers, buffer->handle & CAM_MEM_SLOT_MASK);
	mutex_unlock(&mem->lock);
	if (!buffer)
		return -EINVAL;

	cam_crm_mem_put(buffer);

	return 0;
}

static int cam_crm_cache_ops(struct cam_crm_memory *mem, void __user *arg)
{
	struct cam_mem_cache_ops_cmd cmd;
	enum dma_data_direction direction;
	struct cam_crm_buffer *buffer;
	int ret;

	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;

	switch (cmd.mem_cache_ops) {
	case CAM_MEM_CLEAN_CACHE:
		direction = DMA_TO_DEVICE;
		break;
	case CAM_MEM_INV_CACHE:
		direction = DMA_FROM_DEVICE;
		break;
	case CAM_MEM_CLEAN_INV_CACHE:
		direction = DMA_BIDIRECTIONAL;
		break;
	default:
		return -EINVAL;
	}

	buffer = cam_crm_mem_get(mem, cmd.buf_handle);
	if (!buffer)
		return -EINVAL;

	ret = dma_buf_begin_cpu_access(buffer->dmabuf, direction);
	if (!ret)
		ret = dma_buf_end_cpu_access(buffer->dmabuf, direction);
	cam_crm_mem_put(buffer);

	return ret;
}

int cam_crm_mem_ioctl(struct cam_crm_memory *mem, const struct cam_control *ctl)
{
	void __user *arg = u64_to_user_ptr(ctl->handle);

	if (!arg)
		return -EINVAL;

	switch (ctl->op_code) {
	case CAM_REQ_MGR_ALLOC_BUF:
		if (ctl->size != sizeof(struct cam_mem_mgr_alloc_cmd))
			return -EINVAL;
		return cam_crm_alloc(mem, arg);
	case CAM_REQ_MGR_MAP_BUF:
		if (ctl->size != sizeof(struct cam_mem_mgr_map_cmd))
			return -EINVAL;
		return cam_crm_map(mem, arg);
	case CAM_REQ_MGR_RELEASE_BUF:
		if (ctl->size != sizeof(struct cam_mem_mgr_release_cmd))
			return -EINVAL;
		return cam_crm_release(mem, arg);
	case CAM_REQ_MGR_CACHE_OPS:
		if (ctl->size != sizeof(struct cam_mem_cache_ops_cmd))
			return -EINVAL;
		return cam_crm_cache_ops(mem, arg);
	default:
		return -ENOIOCTLCMD;
	}
}
