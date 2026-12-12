// SPDX-License-Identifier: GPL-2.0-only
/* MSM NPU network, buffer and property interface. */

#include <linux/compat.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/msm_npu.h>

#include "npu.h"

struct npu_client {
	struct npu *npu;
	struct list_head list;
	struct list_head buffers;
};

struct npu_buffer {
	struct list_head list;
	struct dma_buf *buf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	dma_addr_t addr;
	u32 size;
	int fd;
};

static struct npu_buffer *npu_find_buffer(struct npu_client *client, u64 addr, u32 size)
{
	struct npu_buffer *buf;

	list_for_each_entry(buf, &client->buffers, list)
		if (addr == buf->addr && size <= buf->size)
			return buf;

	return NULL;
}

static void npu_drop_buffer(struct npu_buffer *buf)
{
	list_del(&buf->list);
	dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(buf->buf, buf->attach);
	dma_buf_put(buf->buf);
	kfree(buf);
}

static int npu_map(struct npu_client *client, void __user *arg)
{
	struct msm_npu_map_buf_ioctl req;
	struct npu_buffer *buf;
	struct scatterlist *sg;
	u64 next;
	int i, ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!req.size || req.buf_ion_hdl < 0)
		return -EINVAL;

	list_for_each_entry(buf, &client->buffers, list)
		if (buf->fd == req.buf_ion_hdl)
			return -EEXIST;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return -ENOMEM;
	buf->fd = req.buf_ion_hdl;
	buf->buf = dma_buf_get(buf->fd);
	if (IS_ERR(buf->buf)) {
		ret = PTR_ERR(buf->buf);
		goto free;
	}
	if (req.size > buf->buf->size) {
		ret = -EINVAL;
		goto put;
	}

	buf->attach = dma_buf_attach(buf->buf, client->npu->dev);
	if (IS_ERR(buf->attach)) {
		ret = PTR_ERR(buf->attach);
		goto put;
	}
	buf->sgt = dma_buf_map_attachment_unlocked(buf->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(buf->sgt)) {
		ret = PTR_ERR(buf->sgt);
		goto detach;
	}

	/* The M0 firmware accepts one contiguous 32-bit IOVA per buffer. */
	ret = -ERANGE;
	if (!buf->sgt->nents)
		goto unmap;
	buf->addr = sg_dma_address(buf->sgt->sgl);
	buf->size = req.size;
	next = buf->addr;
	for_each_sgtable_dma_sg(buf->sgt, sg, i) {
		if (next != sg_dma_address(sg) || !sg_dma_len(sg) ||
		    check_add_overflow(next, sg_dma_len(sg), &next) || next > BIT_ULL(32))
			goto unmap;
	}
	if (next - buf->addr < buf->size)
		goto unmap;

	req.npu_phys_addr = buf->addr;
	if (copy_to_user(arg, &req, sizeof(req))) {
		ret = -EFAULT;
		goto unmap;
	}
	list_add_tail(&buf->list, &client->buffers);
	return 0;

unmap:
	dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, DMA_BIDIRECTIONAL);
detach:
	dma_buf_detach(buf->buf, buf->attach);
put:
	dma_buf_put(buf->buf);
free:
	kfree(buf);
	return ret;
}

static int npu_unmap(struct npu_client *client, void __user *arg)
{
	struct msm_npu_unmap_buf_ioctl req;
	struct npu *npu = client->npu;
	struct npu_buffer *buf;
	int i;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	buf = npu_find_buffer(client, req.npu_phys_addr, 1);
	if (!buf || buf->addr != req.npu_phys_addr || req.buf_ion_hdl != buf->fd)
		return -ENOENT;
	for (i = 0; i < ARRAY_SIZE(npu->networks); i++)
		if (npu->networks[i].buf == buf)
			return -EBUSY;

	npu_drop_buffer(buf);
	return 0;
}

static struct npu_network *npu_find_network(struct npu_client *client, u32 handle)
{
	struct npu *npu = client->npu;
	int i;

	for (i = 0; i < ARRAY_SIZE(npu->networks); i++) {
		struct npu_network *net = &npu->networks[i];

		if (net->owner == client && net->handle == handle)
			return net;
	}
	return NULL;
}

static int npu_drop_network(struct npu *npu, struct npu_network *net)
{
	int ret = -EIO;

	if (npu->running && !READ_ONCE(npu->failed)) {
		npu->cmd->data[0] = net->handle;
		ret = npu_xfer(npu, NPU_CMD_UNLOAD, 0, sizeof(u32));
		if (!ret && (npu->reply->size < sizeof(*npu->reply) + sizeof(u32) ||
			     npu->reply->data[0] != net->handle))
			ret = -EPROTO;
	}

	/* Quiesce DMA before a client may release a still-live model. */
	if (ret)
		npu_abort(npu);
	*net = (struct npu_network){ };
	if (npu_update_level(npu))
		npu_abort(npu);
	npu_fw_release(npu);
	return ret;
}

static int npu_build_load(struct npu *npu, struct msm_npu_load_network_ioctl_v2 *req,
			  unsigned int id, bool v2)
{
	struct msm_npu_patch_info_v2 *patch = (void *)&npu->cmd->data[5];
	size_t bytes = req->patch_info_num * sizeof(*patch);
	u32 *data = npu->cmd->data;

	data[0] = id;
	data[1] = req->first_block_size;
	data[2] = lower_32_bits(req->buf_phys_addr);
	data[3] = 0;
	if (!v2)
		return npu_xfer(npu, NPU_CMD_LOAD, 0, 4 * sizeof(u32));

	data[3] = req->num_layers;
	data[4] = req->patch_info_num;
	if (bytes && copy_from_user(patch, u64_to_user_ptr(req->patch_info), bytes))
		return -EFAULT;

	for (u32 i = 0; i < req->patch_info_num; i++) {
		u32 len = patch[i].instruction_size_in_bytes;

		if (len > req->buf_size || patch[i].loc_offset > req->buf_size - len)
			return -EINVAL;
	}
	return npu_xfer(npu, NPU_CMD_LOAD_V2, 0, 5 * sizeof(u32) + bytes);
}

static int npu_load(struct npu_client *client, void __user *arg, bool v2)
{
	struct msm_npu_load_network_ioctl_v2 req = { };
	struct msm_npu_load_network_ioctl v1;
	struct npu *npu = client->npu;
	struct npu_network *net;
	struct npu_buffer *buf;
	u32 __user *result;
	int i, ret;

	if (v2) {
		if (copy_from_user(&req, arg, sizeof(req)))
			return -EFAULT;
		result = &((struct msm_npu_load_network_ioctl_v2 __user *)arg)->network_hdl;
	} else {
		if (copy_from_user(&v1, arg, sizeof(v1)))
			return -EFAULT;
		req.buf_ion_hdl = v1.buf_ion_hdl;
		req.buf_phys_addr = v1.buf_phys_addr;
		req.buf_size = v1.buf_size;
		req.first_block_size = v1.first_block_size;
		req.perf_mode = v1.perf_mode;
		result = &((struct msm_npu_load_network_ioctl __user *)arg)->network_hdl;
	}

	if (!req.first_block_size || req.first_block_size > req.buf_size ||
	    req.patch_info_num > NPU_MAX_PATCHES)
		return -EINVAL;
	buf = npu_find_buffer(client, req.buf_phys_addr, req.buf_size);
	if (!buf || buf->fd != req.buf_ion_hdl)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(npu->networks); i++)
		if (!npu->networks[i].owner)
			break;
	if (i == ARRAY_SIZE(npu->networks))
		return -ENOSPC;

	ret = npu_fw_get(npu);
	if (ret)
		return ret;

	net = &npu->networks[i];
	net->owner = client;
	net->buf = buf;
	net->initial_mode = min(req.perf_mode ?: npu->num_levels, npu->num_levels);
	net->mode = net->initial_mode;
	ret = npu_update_level(npu);
	if (ret)
		goto release;

	dma_sync_sgtable_for_device(npu->dev, buf->sgt, DMA_BIDIRECTIONAL);
	ret = npu_build_load(npu, &req, i + 1, v2);
	dma_sync_sgtable_for_cpu(npu->dev, buf->sgt, DMA_BIDIRECTIONAL);
	if (ret)
		goto release;
	if (npu->reply->size < sizeof(*npu->reply) + sizeof(u32) ||
	    npu->reply->data[0] >> 16 != i + 1) {
		npu_abort(npu);
		ret = -EPROTO;
		goto release;
	}

	net->handle = npu->reply->data[0];
	if (put_user(net->handle, result)) {
		npu_drop_network(npu, net);
		return -EFAULT;
	}
	return 0;

release:
	*net = (struct npu_network){ };
	if (npu_update_level(npu))
		npu_abort(npu);
	npu_fw_put(npu);
	return ret;
}

static int npu_execute(struct npu_client *client, enum npu_command type, u32 flags, size_t len)
{
	struct npu *npu = client->npu;
	struct npu_buffer *buf;
	int ret;

	npu_rm_activity(npu, true);
	ret = npu_update_level(npu);
	if (!ret) {
		list_for_each_entry(buf, &client->buffers, list)
			dma_sync_sgtable_for_device(npu->dev, buf->sgt, DMA_BIDIRECTIONAL);
		ret = npu_xfer(npu, type, flags, len);
		list_for_each_entry(buf, &client->buffers, list)
			dma_sync_sgtable_for_cpu(npu->dev, buf->sgt, DMA_BIDIRECTIONAL);
	}
	npu_rm_activity(npu, false);
	return ret;
}

struct npu_patch {
	u32 value;
	struct msm_npu_patch_info info;
};

struct npu_exec {
	u32 count;
	struct npu_patch patch[2];
	u32 handle;
};

static int npu_execute_v1(struct npu_client *client, void __user *arg)
{
	struct msm_npu_exec_network_ioctl req;
	struct npu *npu = client->npu;
	struct npu_exec *pkt = (void *)npu->cmd->data;
	struct msm_npu_layer *layers[] = { &req.input_layers[0], &req.output_layers[0] };
	/* Three timing counters, the layer count and 110 per-layer ticks. */
	const int stats_words = 4 + 110;
	int i, ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!npu_find_network(client, req.network_hdl) || !req.patching_required ||
	    req.input_layer_num != 1 || req.output_layer_num != 1)
		return -EINVAL;
	if (req.async)
		return -EOPNOTSUPP;

	pkt->count = ARRAY_SIZE(layers);
	pkt->handle = req.network_hdl;
	for (i = 0; i < ARRAY_SIZE(layers); i++) {
		struct msm_npu_layer *layer = layers[i];

		if (!npu_find_buffer(client, layer->buf_phys_addr, layer->buf_size ?: 1))
			return -EINVAL;
		pkt->patch[i].value = lower_32_bits(layer->buf_phys_addr);
		pkt->patch[i].info = layer->patch_info;
	}

	ret = npu_execute(client, NPU_CMD_EXECUTE, 0xf, sizeof(*pkt));
	if (ret)
		return ret;
	if (npu->reply->size < sizeof(*npu->reply) + (stats_words + 1) * sizeof(u32) ||
	    npu->reply->data[stats_words] != req.network_hdl) {
		npu_abort(npu);
		return -EPROTO;
	}
	return 0;
}

static int npu_execute_v2(struct npu_client *client, void __user *arg)
{
	struct msm_npu_exec_network_ioctl_v2 req;
	struct msm_npu_patch_buf_info *patch __free(kfree) = NULL;
	struct npu *npu = client->npu;
	u32 *data = npu->cmd->data;
	u32 bytes, count;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	count = req.patch_buf_info_num;
	if (!npu_find_network(client, req.network_hdl) || !count || count > NPU_MAX_PATCHES ||
	    req.stats_buf_size > SZ_16K)
		return -EINVAL;
	if (req.async)
		return -EOPNOTSUPP;

	patch = memdup_array_user(u64_to_user_ptr(req.patch_buf_info), count, sizeof(*patch));
	if (IS_ERR(patch))
		return PTR_ERR(patch);

	data[0] = req.network_hdl;
	data[1] = count;
	for (u32 i = 0; i < count; i++) {
		if (!npu_find_buffer(client, patch[i].buf_phys_addr, 1))
			return -EINVAL;
		data[2 + i * 2] = lower_32_bits(patch[i].buf_phys_addr);
		data[3 + i * 2] = patch[i].buf_id;
	}

	ret = npu_execute(client, NPU_CMD_EXECUTE_V2, req.flags, (2 + 2 * count) * sizeof(u32));
	if (ret)
		return ret;

	if (npu->reply->size < sizeof(*npu->reply) + sizeof(u32) ||
	    npu->reply->data[0] != req.network_hdl) {
		npu_abort(npu);
		return -EPROTO;
	}

	bytes = npu->reply->size - sizeof(*npu->reply) - sizeof(u32);
	req.stats_buf_size = min(bytes, req.stats_buf_size);
	if (req.stats_buf_size && copy_to_user(u64_to_user_ptr(req.stats_buf_addr),
					       &npu->reply->data[1], req.stats_buf_size))
		return -EFAULT;
	return copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;
}

int npu_set_fw(struct npu *npu, bool enable)
{
	int ret;

	lockdep_assert_held(&npu->lock);
	if (enable == npu->manual_fw)
		return enable && (!npu->running || READ_ONCE(npu->failed)) ? -EIO : 0;
	if (enable) {
		ret = npu_fw_get(npu);
		if (ret)
			return ret;
	} else {
		npu_fw_put(npu);
	}

	npu->manual_fw = enable;
	return 0;
}

static int npu_fw_property(struct npu *npu, struct msm_npu_property *prop, bool set)
{
	u32 *data = npu->cmd->data;
	u32 count = prop->num_of_params;
	int ret;

	if (count > PROP_PARAM_MAX_SIZE || prop->prop_id < MSM_NPU_FW_PROP_ID_START ||
	    prop->prop_id > MSM_NPU_PROP_ID_FW_GETCAPS)
		return -EINVAL;

	if (set) {
		if (prop->prop_id != MSM_NPU_PROP_ID_DCVS_MODE || count != 1)
			return -EINVAL;
		prop->prop_param[0] = min(prop->prop_param[0], npu->num_levels - 1);
	}

	data[0] = prop->prop_id;
	data[1] = count;
	data[2] = prop->network_hdl;
	memcpy(&data[3], prop->prop_param, count * sizeof(u32));
	ret = npu_xfer(npu, set ? NPU_CMD_SET_PROP : NPU_CMD_GET_PROP, 0,
		       (3 + count) * sizeof(u32));
	if (ret)
		return ret;

	data = npu->reply->data;
	if (npu->reply->size < sizeof(*npu->reply) + 3 * sizeof(u32) ||
	    data[0] != prop->prop_id || data[2] != prop->network_hdl)
		return -EPROTO;

	if (set) {
		if (!prop->network_hdl)
			npu->dcvs_mode = prop->prop_param[0];
		return 0;
	}

	count = data[1];
	if (count > PROP_PARAM_MAX_SIZE ||
	    npu->reply->size < sizeof(*npu->reply) + (3 + count) * sizeof(u32))
		return -EPROTO;
	prop->num_of_params = count;
	memcpy(prop->prop_param, &data[3], count * sizeof(u32));
	return 0;
}

int npu_set_dcvs(struct npu *npu, u32 value)
{
	struct msm_npu_property prop = {
		.prop_id = MSM_NPU_PROP_ID_DCVS_MODE,
		.num_of_params = 1,
		.prop_param = { value },
	};

	return npu_fw_property(npu, &prop, true);
}

static int npu_property(struct npu_client *client, void __user *arg, bool set)
{
	struct npu *npu = client->npu;
	struct npu_network *net = NULL;
	struct msm_npu_property prop;
	u32 *value = prop.prop_param;
	int ret = 0;

	if (copy_from_user(&prop, arg, sizeof(prop)))
		return -EFAULT;
	if (prop.network_hdl) {
		net = npu_find_network(client, prop.network_hdl);
		if (!net)
			return -ENOENT;
	}

	if (set) {
		switch (prop.prop_id) {
		case MSM_NPU_PROP_ID_FW_STATE:
			return npu_set_fw(npu, *value);
		case MSM_NPU_PROP_ID_PERF_MODE:
			if (*value > npu->num_levels)
				return -EINVAL;
			if (net)
				net->mode = *value ?: net->initial_mode;
			else
				npu->override = *value;
			return npu_update_level(npu);
		default:
			return npu_fw_property(npu, &prop, true);
		}
	}

	switch (prop.prop_id) {
	case MSM_NPU_PROP_ID_FW_STATE:
		*value = npu->running;
		break;
	case MSM_NPU_PROP_ID_PERF_MODE:
		*value = net ? net->mode : npu->override;
		break;
	case MSM_NPU_PROP_ID_PERF_MODE_MAX:
		*value = npu->num_levels;
		break;
	case MSM_NPU_PROP_ID_DRV_VERSION:
	case MSM_NPU_PROP_ID_DRV_FEATURE:
		*value = 0;
		break;
	case MSM_NPU_PROP_ID_HARDWARE_VERSION:
		ret = npu_power_on(npu);
		if (ret)
			return ret;
		*value = npu->hw_version;
		npu_power_off(npu);
		break;
	default:
		ret = npu_fw_property(npu, &prop, false);
		if (ret)
			return ret;
		break;
	}
	return copy_to_user(arg, &prop, sizeof(prop)) ? -EFAULT : 0;
}

static long npu_ioctl(struct file *file, unsigned int cmd, unsigned long value)
{
	struct npu_client *client = file->private_data;
	struct npu *npu = client->npu;
	struct msm_npu_get_info_ioctl info = {
		.firmware_version = 0x1000,
		.flags = npu->num_levels,
	};
	struct msm_npu_unload_network_ioctl req;
	struct npu_network *net;
	void __user *arg = (void __user *)value;

	ACQUIRE(mutex_intr, lock)(&npu->lock);
	if (ACQUIRE_ERR(mutex_intr, &lock))
		return -ERESTARTSYS;
	if (npu->removed)
		return -ENODEV;
	if (npu->running && READ_ONCE(npu->failed))
		npu_abort(npu);

	switch (cmd) {
	case MSM_NPU_GET_INFO:
		return copy_to_user(arg, &info, sizeof(info)) ? -EFAULT : 0;
	case MSM_NPU_MAP_BUF:
		return npu_map(client, arg);
	case MSM_NPU_UNMAP_BUF:
		return npu_unmap(client, arg);
	case MSM_NPU_LOAD_NETWORK:
	case MSM_NPU_LOAD_NETWORK_V2:
		return npu_load(client, arg, cmd == MSM_NPU_LOAD_NETWORK_V2);
	case MSM_NPU_UNLOAD_NETWORK:
		if (copy_from_user(&req, arg, sizeof(req)))
			return -EFAULT;
		net = npu_find_network(client, req.network_hdl);
		return net ? npu_drop_network(npu, net) : -ENOENT;
	case MSM_NPU_EXEC_NETWORK:
		return npu_execute_v1(client, arg);
	case MSM_NPU_EXEC_NETWORK_V2:
		return npu_execute_v2(client, arg);
	case MSM_NPU_SET_PROP:
	case MSM_NPU_GET_PROP:
		return npu_property(client, arg, cmd == MSM_NPU_SET_PROP);
	default:
		return -ENOTTY;
	}
}

static int npu_open(struct inode *inode, struct file *file)
{
	struct npu *npu = container_of(inode->i_cdev, struct npu, cdev);
	struct npu_client *client;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	client = kzalloc_obj(*client);
	if (!client)
		return -ENOMEM;
	get_device(&npu->node);
	client->npu = npu;
	INIT_LIST_HEAD(&client->buffers);
	list_add(&client->list, &npu->clients);
	file->private_data = client;
	return 0;
}

static void npu_release_client(struct npu_client *client)
{
	struct npu *npu = client->npu;
	struct npu_buffer *buf, *tmp;
	int i;

	for (i = 0; i < ARRAY_SIZE(npu->networks); i++)
		if (npu->networks[i].owner == client)
			npu_drop_network(npu, &npu->networks[i]);

	list_for_each_entry_safe(buf, tmp, &client->buffers, list)
		npu_drop_buffer(buf);
}

static int npu_release(struct inode *inode, struct file *file)
{
	struct npu_client *client = file->private_data;
	struct npu *npu = client->npu;

	scoped_guard(mutex, &npu->lock) {
		if (!npu->removed)
			npu_release_client(client);
		list_del(&client->list);
	}
	kfree(client);
	put_device(&npu->node);
	return 0;
}

void npu_clients_remove(struct npu *npu)
{
	struct npu_client *client;

	lockdep_assert_held(&npu->lock);
	list_for_each_entry(client, &npu->clients, list)
		npu_release_client(client);
}

const struct file_operations npu_fops = {
	.owner = THIS_MODULE,
	.open = npu_open,
	.release = npu_release,
	.unlocked_ioctl = npu_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};
