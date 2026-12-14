// SPDX-License-Identifier: GPL-2.0-only
#include <linux/dma-buf.h>
#include <linux/dma-buf/qcom_secure_buffer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>

#include "core.h"
#include "secure.h"

#define VENUS_SECURE_DOMAINS (QCOM_SECURE_BUFFER_NONPIXEL - \
			      QCOM_SECURE_BUFFER_BITSTREAM + 1)

struct venus_secure_session {
	struct device *devices[VENUS_SECURE_DOMAINS];
	unsigned long generation;
	bool uncertain;
};

struct venus_secure_buffer {
	struct list_head list;
	struct venus_inst *inst;
	struct device *dev;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	unsigned long generation;
	dma_addr_t iova;
	size_t size;
};

static void venus_secure_unmap(struct venus_secure_buffer *buf)
{
	struct dma_buf *dmabuf = buf->attach->dmabuf;

	if (buf->sgt)
		dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(dmabuf, buf->attach);
	dma_buf_put(dmabuf);
	put_device(buf->dev);
	kfree(buf);
}

void venus_secure_release(struct venus_secure_buffer *buf)
{
	struct venus_inst *inst = buf->inst;
	struct venus_core *core = inst->core;

	scoped_guard(spinlock, &core->secure_lock) {
		if (buf->sgt &&
		    ((inst->secure && READ_ONCE(inst->secure->uncertain)) ||
		     test_bit(0, &core->sys_error)) &&
		    buf->generation == core->secure_generation) {
			list_add_tail(&buf->list, &core->secure_retired);
			return;
		}
	}

	venus_secure_unmap(buf);
}

void venus_secure_reclaim(struct venus_core *core)
{
	struct venus_secure_buffer *buf, *next;
	LIST_HEAD(retired);

	scoped_guard(spinlock, &core->secure_lock) {
		core->secure_generation++;
		list_splice_init(&core->secure_retired, &retired);
	}

	list_for_each_entry_safe(buf, next, &retired, list) {
		list_del_init(&buf->list);
		venus_secure_unmap(buf);
	}
}

void venus_secure_fail(struct venus_inst *inst)
{
	if (!inst->secure)
		return;

	WRITE_ONCE(inst->secure->uncertain, true);
	inst->core->core_ops->event_notify(inst->core, EVT_SYS_ERROR);
}
EXPORT_SYMBOL_GPL(venus_secure_fail);

bool venus_secure_usable(struct venus_inst *inst)
{
	struct venus_secure_session *secure = inst->secure;
	struct venus_core *core = inst->core;

	return !secure || (!READ_ONCE(secure->uncertain) &&
			   !test_bit(0, &core->sys_error) &&
			   secure->generation == READ_ONCE(core->secure_generation));
}
EXPORT_SYMBOL_GPL(venus_secure_usable);

static int venus_secure_map(void *priv)
{
	struct venus_secure_buffer *buf = priv;
	struct venus_inst *inst = buf->inst;
	struct sg_table *sgt;
	dma_addr_t iova;

	if (!venus_secure_usable(inst) || test_bit(0, &inst->core->sys_error))
		return -EIO;
	if (buf->sgt)
		return 0;

	buf->generation = inst->secure ? inst->secure->generation :
			  READ_ONCE(inst->core->secure_generation);
	sgt = dma_buf_map_attachment_unlocked(buf->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);

	iova = sg_dma_address(sgt->sgl);
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < buf->size ||
	    iova > U32_MAX || buf->size - 1 > U32_MAX - iova) {
		dma_buf_unmap_attachment_unlocked(buf->attach, sgt, DMA_BIDIRECTIONAL);
		return -ERANGE;
	}

	buf->sgt = sgt;
	buf->iova = iova;
	return 0;
}

static struct venus_secure_buffer *
venus_secure_attach(struct venus_inst *inst, struct device *dev,
		    struct dma_buf *dmabuf, size_t size,
		    enum qcom_secure_buffer_type type)
{
	struct venus_secure_buffer *buf;
	int ret;

	if (!size || size > dmabuf->size || !qcom_secure_buffer_owned(dmabuf, type) ||
	    !qcom_video_secure_context(dev, type))
		return ERR_PTR(-EACCES);

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->inst = inst;
	buf->attach = dma_buf_attach(dmabuf, dev);
	if (IS_ERR(buf->attach)) {
		ret = PTR_ERR(buf->attach);
		kfree(buf);
		return ERR_PTR(ret);
	}

	get_dma_buf(dmabuf);
	buf->dev = get_device(dev);
	buf->size = size;
	return buf;
}

static void *venus_secure_attach_dmabuf(struct vb2_buffer *vb,
				       struct device *dev, struct dma_buf *dmabuf,
				       unsigned long size)
{
	struct venus_inst *inst = vb2_get_drv_priv(vb->vb2_queue);
	enum qcom_secure_buffer_type type = V4L2_TYPE_IS_OUTPUT(vb->type) ?
		QCOM_SECURE_BUFFER_BITSTREAM : QCOM_SECURE_BUFFER_PIXEL;

	return venus_secure_attach(inst, dev, dmabuf, size, type);
}

static void venus_secure_detach_dmabuf(void *priv)
{
	venus_secure_release(priv);
}

static void venus_secure_unmap_dmabuf(void *priv)
{
	/* Keep the hardware mapping until the attachment is released. */
}

static void *venus_secure_cookie(struct vb2_buffer *vb, void *priv)
{
	struct venus_secure_buffer *buf = priv;

	return &buf->iova;
}

static const struct vb2_mem_ops venus_secure_memops = {
	.attach_dmabuf = venus_secure_attach_dmabuf,
	.detach_dmabuf = venus_secure_detach_dmabuf,
	.map_dmabuf = venus_secure_map,
	.unmap_dmabuf = venus_secure_unmap_dmabuf,
	.cookie = venus_secure_cookie,
};

static struct device *venus_secure_device(struct venus_secure_session *secure,
					  enum qcom_secure_buffer_type type)
{
	return secure->devices[type - QCOM_SECURE_BUFFER_BITSTREAM];
}

static struct device *venus_secure_get_device(struct venus_core *core,
					      enum qcom_secure_buffer_type type);

struct venus_secure_buffer *
venus_secure_alloc(struct venus_inst *inst, u32 buftype, size_t size,
		   dma_addr_t *iova)
{
	enum qcom_secure_buffer_type type;
	struct venus_secure_buffer *buf;
	struct dma_buf *dmabuf;
	struct device *dev;
	int ret;

	switch (buftype) {
	case HFI_BUFFER_INTERNAL_SCRATCH(HFI_VERSION_4XX):
		type = QCOM_SECURE_BUFFER_BITSTREAM;
		break;
	case HFI_BUFFER_INTERNAL_PERSIST:
		type = inst->session_type == VIDC_SESSION_TYPE_ENC ?
		       QCOM_SECURE_BUFFER_NONPIXEL :
		       QCOM_SECURE_BUFFER_BITSTREAM;
		break;
	case HFI_BUFFER_INTERNAL_SCRATCH_1(HFI_VERSION_4XX):
	case HFI_BUFFER_INTERNAL_PERSIST_1:
		type = QCOM_SECURE_BUFFER_NONPIXEL;
		break;
	case HFI_BUFFER_INTERNAL_SCRATCH_2(HFI_VERSION_4XX):
	case HFI_BUFFER_OUTPUT:
	case HFI_BUFFER_OUTPUT2:
		type = QCOM_SECURE_BUFFER_PIXEL;
		break;
	default:
		return ERR_PTR(-EINVAL);
	}

	if (inst->secure) {
		dev = get_device(venus_secure_device(inst->secure, type));
	} else {
		dev = venus_secure_get_device(inst->core, type);
		if (IS_ERR(dev))
			return ERR_CAST(dev);
	}

	dmabuf = qcom_secure_buffer_alloc(size, type);
	if (IS_ERR(dmabuf)) {
		put_device(dev);
		return ERR_CAST(dmabuf);
	}

	buf = venus_secure_attach(inst, dev, dmabuf, size, type);
	dma_buf_put(dmabuf);
	put_device(dev);
	if (IS_ERR(buf))
		return buf;

	ret = venus_secure_map(buf);
	if (ret) {
		venus_secure_unmap(buf);
		return ERR_PTR(ret);
	}

	*iova = buf->iova;
	return buf;
}

bool venus_secure_codec(u32 format)
{
	return format == V4L2_PIX_FMT_H264 || format == V4L2_PIX_FMT_HEVC ||
	       format == V4L2_PIX_FMT_MPEG2 || format == V4L2_PIX_FMT_VP9;
}
EXPORT_SYMBOL_GPL(venus_secure_codec);

int venus_secure_configure(struct venus_inst *inst)
{
	struct hfi_enable enable = { .enable = 1 };

	if (!inst->secure)
		return 0;
	if (!venus_secure_usable(inst))
		return -EIO;

	return hfi_session_set_property(inst, HFI_PROPERTY_PARAM_SECURE_SESSION, &enable);
}
EXPORT_SYMBOL_GPL(venus_secure_configure);

struct venus_secure_cache {
	struct list_head node;
	struct venus_core *core;
	struct device *devices[VENUS_SECURE_DOMAINS];
};

static DEFINE_MUTEX(venus_secure_cache_lock);
static LIST_HEAD(venus_secure_caches);

static void venus_secure_cache_drop(void *data)
{
	struct venus_secure_cache *cache = data;
	unsigned int i;

	scoped_guard(mutex, &venus_secure_cache_lock)
		list_del(&cache->node);

	for (i = 0; i < ARRAY_SIZE(cache->devices); i++)
		put_device(cache->devices[i]);
	kfree(cache);
}

static struct venus_secure_cache *venus_secure_cache_get(struct venus_core *core)
{
	struct venus_secure_cache *cache;
	unsigned int i;
	int ret;

	lockdep_assert_held(&venus_secure_cache_lock);
	list_for_each_entry(cache, &venus_secure_caches, node) {
		if (cache->core == core)
			return cache;
	}

	cache = kzalloc_obj(*cache);
	if (!cache)
		return ERR_PTR(-ENOMEM);
	cache->core = core;

	for_each_available_child_of_node_scoped(core->dev->of_node, child) {
		struct platform_device *pdev;

		if (!of_device_is_compatible(child, "qcom,sm8150-venus-secure-context"))
			continue;

		pdev = of_find_device_by_node(child);
		if (!pdev)
			continue;

		for (i = 0; i < ARRAY_SIZE(cache->devices); i++) {
			enum qcom_secure_buffer_type type = QCOM_SECURE_BUFFER_BITSTREAM + i;

			if (cache->devices[i] || !qcom_video_secure_context(&pdev->dev, type))
				continue;

			cache->devices[i] = get_device(&pdev->dev);
			break;
		}
		put_device(&pdev->dev);
	}

	for (i = 0; i < ARRAY_SIZE(cache->devices); i++) {
		if (!cache->devices[i]) {
			ret = -ENODEV;
			goto err_put;
		}
	}

	ret = devm_add_action(core->dev, venus_secure_cache_drop, cache);
	if (ret)
		goto err_put;

	list_add(&cache->node, &venus_secure_caches);
	return cache;

err_put:
	for (i = 0; i < ARRAY_SIZE(cache->devices); i++)
		put_device(cache->devices[i]);
	kfree(cache);
	return ERR_PTR(ret);
}

static void venus_secure_put_devices(struct venus_secure_session *secure)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(secure->devices); i++)
		put_device(secure->devices[i]);
	kfree(secure);
}

static struct device *venus_secure_get_device(struct venus_core *core,
					      enum qcom_secure_buffer_type type)
{
	struct venus_secure_cache *cache;

	guard(mutex)(&venus_secure_cache_lock);
	cache = venus_secure_cache_get(core);
	if (IS_ERR(cache))
		return ERR_CAST(cache);

	return get_device(cache->devices[type - QCOM_SECURE_BUFFER_BITSTREAM]);
}

static int venus_secure_get_devices(struct venus_core *core,
				    struct venus_secure_session *secure)
{
	struct venus_secure_cache *cache;
	unsigned int i;

	guard(mutex)(&venus_secure_cache_lock);
	cache = venus_secure_cache_get(core);
	if (IS_ERR(cache))
		return PTR_ERR(cache);

	for (i = 0; i < ARRAY_SIZE(secure->devices); i++)
		secure->devices[i] = get_device(cache->devices[i]);

	return 0;
}

int venus_secure_enable(struct venus_inst *inst)
{
	struct venus_core *core = inst->core;
	struct venus_secure_session *secure;
	struct vb2_queue *src, *dst;
	int ret;

	guard(mutex)(&inst->ctx_q_lock);
	if (inst->secure)
		return venus_secure_usable(inst) ? 0 : -EIO;

	if (!IS_REACHABLE(CONFIG_DMABUF_HEAPS_QCOM_SECURE_VIDEO) ||
	    !core->msm_vidc || !core->use_tz || !core->res->cp_size ||
	    !core->res->max_secure_sessions || !IS_V4(core) ||
	    !venus_secure_codec(inst->fmt_out->pixfmt))
		return -EOPNOTSUPP;

	src = v4l2_m2m_get_src_vq(inst->m2m_ctx);
	dst = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
	if (vb2_is_busy(src) || vb2_is_busy(dst))
		return -EBUSY;

	secure = kzalloc_obj(*secure);
	if (!secure)
		return -ENOMEM;

	ret = venus_secure_get_devices(core, secure);
	if (ret)
		goto put_devices;

	if (!atomic_add_unless(&core->secure_count, 1, core->res->max_secure_sessions)) {
		ret = -EBUSY;
		goto put_devices;
	}

	ret = pm_runtime_resume_and_get(core->dev_dec);
	if (ret < 0)
		goto put_slot;

	scoped_guard(mutex, &inst->lock) {
		if (test_bit(0, &core->sys_error)) {
			ret = -EIO;
		} else if (inst->state != INST_UNINIT && inst->state != INST_INIT) {
			ret = -EBUSY;
		} else {
			secure->generation = READ_ONCE(core->secure_generation);
			inst->secure = secure;
			if (inst->state == INST_INIT)
				ret = venus_secure_configure(inst);
		}
		if (ret)
			inst->secure = NULL;
	}
	pm_runtime_put_autosuspend(core->dev_dec);
	if (ret)
		goto put_slot;

	src->dev = venus_secure_device(secure, QCOM_SECURE_BUFFER_BITSTREAM);
	dst->dev = venus_secure_device(secure, QCOM_SECURE_BUFFER_PIXEL);
	src->io_modes = VB2_DMABUF;
	dst->io_modes = VB2_DMABUF;
	src->mem_ops = &venus_secure_memops;
	dst->mem_ops = &venus_secure_memops;
	return 0;

put_slot:
	atomic_dec(&core->secure_count);
put_devices:
	venus_secure_put_devices(secure);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_secure_enable);

void venus_secure_close(struct venus_inst *inst)
{
	if (!inst->secure)
		return;

	atomic_dec(&inst->core->secure_count);
	venus_secure_put_devices(inst->secure);
}
EXPORT_SYMBOL_GPL(venus_secure_close);
