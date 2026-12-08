// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "q6dsp-dma.h"

#define SM8150_ADSP_STREAM_ID	0x1b21
#define SM8150_ADSP_IOVA_START	0x10000000
#define SM8150_ADSP_IOVA_END	0x1fffefff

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

static int q6dsp_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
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

	return 0;
}

static const struct of_device_id q6dsp_dma_of_match[2] = {
	{ .compatible = "qcom,sm8150-adsp-dma" },
};
MODULE_DEVICE_TABLE(of, q6dsp_dma_of_match);

static struct platform_driver q6dsp_dma_driver = {
	.probe = q6dsp_dma_probe,
	.driver = {
		.name = "qcom-q6dsp-dma",
		.of_match_table = q6dsp_dma_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(q6dsp_dma_driver);

MODULE_DESCRIPTION("Qualcomm Q6DSP audio DMA device");
MODULE_LICENSE("GPL");
