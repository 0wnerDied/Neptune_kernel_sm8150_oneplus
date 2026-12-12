// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include <sound/memalloc.h>

#include "q6dsp-dma.h"

#define SM8150_ADSP_STREAM_ID	0x1b21
#define SM8150_ADSP_IOVA_START	0x10000000
#define SM8150_ADSP_IOVA_END	0x1fffefff

struct q6dsp_dma_owner {
	struct mutex lock; /* Protects the shutdown generation and retired buffers. */
	struct platform_device *calibration;
	struct list_head retired;
	struct notifier_block ssr_notifier;
	void *ssr;
	u64 generation;
};

struct q6dsp_dma_lease {
	struct q6dsp_dma_owner *owner;
	struct device *dev;
	struct snd_dma_buffer buffer;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	struct list_head node;
	u64 generation;
};

static DEFINE_MUTEX(q6dsp_dma_owner_lock);
static struct q6dsp_dma_owner *q6dsp_dma_owner;
static LIST_HEAD(q6dsp_dma_abandoned);

/**
 * q6dsp_dma_get_device() - Attach a probing consumer to the audio DMA owner
 * @consumer: device with an audio DMA supplier reference
 *
 * A managed device link keeps the supplier bound through consumer teardown.
 *
 * Return: the borrowed DMA device or an error pointer.
 */
struct device *q6dsp_dma_get_device(struct device *consumer)
{
	struct device_node *node __free(device_node) =
		of_parse_phandle(consumer->of_node, "qcom,dma-device", 0);
	struct platform_device *pdev;
	struct device *supplier;
	int ret = 0;

	if (!of_device_is_compatible(node, "qcom,sm8150-adsp-dma"))
		return ERR_PTR(-EINVAL);
	if (!of_device_is_available(node))
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	supplier = &pdev->dev;
	if (!device_link_add(consumer, supplier, DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = -EINVAL;
	else if (!device_is_bound(supplier))
		ret = -EPROBE_DEFER;
	put_device(supplier);

	return ret ? ERR_PTR(ret) : supplier;
}
EXPORT_SYMBOL_GPL(q6dsp_dma_get_device);

/**
 * q6dsp_dma_encode_address() - Encode an audio DMA range for the SM8150 ADSP
 * @iova: address from the audio DMA owner
 * @size: length of the mapped range
 * @addr: output address including the DSP's stream ID
 *
 * Return: zero on success, or -ERANGE when the range is outside the aperture.
 */
int q6dsp_dma_encode_address(dma_addr_t iova, size_t size, phys_addr_t *addr)
{
	if (iova < SM8150_ADSP_IOVA_START || iova > SM8150_ADSP_IOVA_END ||
	    !size || size - 1 > SM8150_ADSP_IOVA_END - iova)
		return -ERANGE;

	*addr = iova | ((u64)(SM8150_ADSP_STREAM_ID & 0xf) << 32);

	return 0;
}
EXPORT_SYMBOL_GPL(q6dsp_dma_encode_address);

/**
 * q6dsp_dma_begin_lease() - Record the owner before a DSP map request
 * @dev: persistent SM8150 audio DMA device
 *
 * The consumer's managed link keeps the DMA owner bound while it holds a
 * lease. Preallocate the retirement record before sending the request.
 *
 * Return: a lease or an error pointer.
 */
struct q6dsp_dma_lease *q6dsp_dma_begin_lease(struct device *dev)
{
	struct q6dsp_dma_owner *owner = dev_get_drvdata(dev);
	struct q6dsp_dma_lease *lease;

	if (!owner->ssr)
		return ERR_PTR(-EOPNOTSUPP);

	lease = kzalloc_obj(*lease);
	if (!lease)
		return ERR_PTR(-ENOMEM);

	lease->owner = owner;
	lease->dev = dev;
	scoped_guard(mutex, &owner->lock)
		lease->generation = owner->generation;

	return lease;
}
EXPORT_SYMBOL_GPL(q6dsp_dma_begin_lease);

static bool q6dsp_dma_retire_lease(struct q6dsp_dma_lease *lease)
{
	struct q6dsp_dma_owner *owner = lease->owner;

	lockdep_assert_held(&owner->lock);
	if (lease->generation != owner->generation)
		return false;

	get_device(lease->dev);
	__module_get(THIS_MODULE);
	list_add_tail(&lease->node, &owner->retired);
	return true;
}

/**
 * q6dsp_dma_release_lease() - End an audio DMA lease
 * @lease: lease created before the map request
 * @buffer: buffer to transfer if the DSP may still access it, or NULL
 *
 * Keep transferred memory and its DMA mapping until LPASS stops. A shutdown
 * that already ended this lease's generation also permits immediate release.
 */
void q6dsp_dma_release_lease(struct q6dsp_dma_lease *lease,
			     struct snd_dma_buffer *buffer)
{
	struct q6dsp_dma_owner *owner = lease->owner;

	if (buffer) {
		guard(mutex)(&owner->lock);
		if (q6dsp_dma_retire_lease(lease)) {
			lease->buffer = *buffer;
			*buffer = (struct snd_dma_buffer) {};
			return;
		}

		snd_dma_free_pages(buffer);
	}

	kfree(lease);
}
EXPORT_SYMBOL_GPL(q6dsp_dma_release_lease);

static void q6dsp_dma_detach_buffer(struct q6dsp_dma_lease *lease)
{
	struct dma_buf_attachment *attach = lease->attachment;
	struct dma_buf *dmabuf = attach->dmabuf;

	dma_buf_unmap_attachment_unlocked(attach, lease->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(dmabuf, attach);
	dma_buf_put(dmabuf);
}

/**
 * q6dsp_dma_import_buffer() - Map a borrowed buffer on the audio DMA owner
 * @dev: linked SM8150 audio DMA supplier
 * @dmabuf: borrowed DMA-BUF
 * @addr: resulting DSP address including its stream ID
 *
 * Return: a lease owning the mapping and its own buffer reference, or an
 * error pointer. The caller releases the lease after DSP unmap or teardown.
 */
struct q6dsp_dma_lease *q6dsp_dma_import_buffer(struct device *dev,
					     struct dma_buf *dmabuf,
					     phys_addr_t *addr)
{
	struct q6dsp_dma_lease *lease;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	int ret;

	lease = q6dsp_dma_begin_lease(dev);
	if (IS_ERR(lease))
		return lease;

	attach = dma_buf_attach(dmabuf, dev);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		goto free_lease;
	}

	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach_buffer;
	}

	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < dmabuf->size) {
		ret = -ERANGE;
		goto unmap_buffer;
	}

	ret = q6dsp_dma_encode_address(sg_dma_address(sgt->sgl), dmabuf->size, addr);
	if (ret)
		goto unmap_buffer;

	get_dma_buf(dmabuf);
	lease->attachment = attach;
	lease->sgt = sgt;
	return lease;

unmap_buffer:
	dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
detach_buffer:
	dma_buf_detach(dmabuf, attach);
free_lease:
	kfree(lease);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(q6dsp_dma_import_buffer);

int q6dsp_dma_send_shared_packet(struct q6dsp_dma_lease *ring,
				 struct q6dsp_dma_lease *position,
				 struct apr_device *adev, struct apr_pkt *pkt)
{
	struct q6dsp_dma_owner *owner = ring->owner;

	/* Keep an old address or handle out of the next LPASS generation. */
	guard(mutex)(&owner->lock);
	if (ring->generation != owner->generation ||
	    (position && (position->owner != owner ||
			  position->generation != owner->generation)))
		return -ESHUTDOWN;

	return apr_send_pkt(adev, pkt);
}

int q6dsp_dma_send_packet(struct q6dsp_dma_lease *lease, struct apr_device *adev,
			  struct apr_pkt *pkt)
{
	return q6dsp_dma_send_shared_packet(lease, NULL, adev, pkt);
}
EXPORT_SYMBOL_GPL(q6dsp_dma_send_packet);

void q6dsp_dma_release_buffer(struct q6dsp_dma_lease *lease, bool retire)
{
	if (retire) {
		guard(mutex)(&lease->owner->lock);
		if (q6dsp_dma_retire_lease(lease))
			return;
	}

	q6dsp_dma_detach_buffer(lease);
	kfree(lease);
}
EXPORT_SYMBOL_GPL(q6dsp_dma_release_buffer);

static int q6dsp_dma_lpass_notify(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct q6dsp_dma_owner *owner =
		container_of(nb, struct q6dsp_dma_owner, ssr_notifier);
	struct q6dsp_dma_lease *lease, *tmp;

	if (event != QCOM_SSR_AFTER_SHUTDOWN)
		return NOTIFY_DONE;

	guard(mutex)(&owner->lock);
	owner->generation++;
	list_for_each_entry_safe(lease, tmp, &owner->retired, node) {
		list_del(&lease->node);
		if (lease->attachment)
			q6dsp_dma_detach_buffer(lease);
		else
			snd_dma_free_pages(&lease->buffer);
		put_device(lease->dev);
		kfree(lease);
		module_put(THIS_MODULE);
	}

	return NOTIFY_OK;
}

static int q6dsp_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct q6dsp_dma_owner *owner;
	struct of_phandle_args spec;
	int ret;

	if (!domain || !iommu_is_dma_domain(domain))
		return dev_err_probe(dev, -ENODEV, "audio DMA requires an IOMMU DMA domain\n");

	ret = of_parse_phandle_with_args(dev->of_node, "iommus", "#iommu-cells", 0, &spec);
	if (ret)
		return ret;

	of_node_put(spec.np);
	if (!spec.args_count || spec.args_count > 2 ||
	    spec.args[0] != SM8150_ADSP_STREAM_ID ||
	    (spec.args_count == 2 && spec.args[1]))
		return dev_err_probe(dev, -EINVAL, "invalid audio DMA stream ID\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dma_set_max_seg_size(dev, SM8150_ADSP_IOVA_END - SM8150_ADSP_IOVA_START + 1);

	owner = devm_kzalloc(dev, sizeof(*owner), GFP_KERNEL);
	if (!owner)
		return -ENOMEM;

	mutex_init(&owner->lock);
	INIT_LIST_HEAD(&owner->retired);
	owner->ssr_notifier.notifier_call = q6dsp_dma_lpass_notify;

	guard(mutex)(&q6dsp_dma_owner_lock);
	if (q6dsp_dma_owner || !list_empty(&q6dsp_dma_abandoned))
		return -EBUSY;

	if (IS_REACHABLE(CONFIG_QCOM_RPROC_COMMON)) {
		owner->ssr = qcom_register_ssr_notifier("lpass", &owner->ssr_notifier);
		if (IS_ERR(owner->ssr))
			return dev_err_probe(dev, PTR_ERR(owner->ssr),
					     "failed to subscribe to LPASS shutdown\n");
	}
	dev_set_drvdata(dev, owner);
	q6dsp_dma_owner = owner;
	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ANDROID_CAL) &&
	    oneplus_sm8150_machine()) {
		owner->calibration = platform_device_register_data(dev, "q6android-cal",
							 PLATFORM_DEVID_NONE, NULL, 0);
		if (IS_ERR(owner->calibration)) {
			q6dsp_dma_owner = NULL;
			if (IS_REACHABLE(CONFIG_QCOM_RPROC_COMMON) && owner->ssr)
				qcom_unregister_ssr_notifier(owner->ssr, &owner->ssr_notifier);
			return dev_err_probe(dev, PTR_ERR(owner->calibration),
					     "failed to register Android calibration device\n");
		}
	}

	return 0;
}

static void q6dsp_dma_remove(struct platform_device *pdev)
{
	struct q6dsp_dma_owner *owner = platform_get_drvdata(pdev);

	if (owner->calibration)
		platform_device_unregister(owner->calibration);
	if (IS_REACHABLE(CONFIG_QCOM_RPROC_COMMON) && owner->ssr)
		qcom_unregister_ssr_notifier(owner->ssr, &owner->ssr_notifier);

	guard(mutex)(&q6dsp_dma_owner_lock);
	q6dsp_dma_owner = NULL;
	if (!list_empty(&owner->retired)) {
		/*
		 * Removing the supplier is not an LPASS shutdown. Retain the
		 * allocations and prevent another owner using the stream ID.
		 */
		list_splice_init(&owner->retired, &q6dsp_dma_abandoned);
		dev_err(&pdev->dev, "LPASS still owns retired DMA buffers\n");
	}
}

static const struct of_device_id q6dsp_dma_of_match[2] = {
	{ .compatible = "qcom,sm8150-adsp-dma" },
};
MODULE_DEVICE_TABLE(of, q6dsp_dma_of_match);

static struct platform_driver q6dsp_dma_driver = {
	.probe = q6dsp_dma_probe,
	.remove = q6dsp_dma_remove,
	.driver = {
		.name = "qcom-q6dsp-dma",
		.of_match_table = q6dsp_dma_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(q6dsp_dma_driver);

MODULE_DESCRIPTION("Qualcomm Q6DSP audio DMA device");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
