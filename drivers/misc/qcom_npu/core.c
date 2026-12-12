// SPDX-License-Identifier: GPL-2.0-only
/* MSM NPU character device for the OnePlus SM8150 vendor runtime. */

#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "npu.h"

static ssize_t caps_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct npu *npu = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	ret = npu_power_on(npu);
	if (ret)
		return ret;
	npu_power_off(npu);
	return sysfs_emit(buf, "hw_version :0x%X\n", npu->hw_version);
}
static DEVICE_ATTR_RO(caps);

static ssize_t pwr_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct npu *npu = dev_get_drvdata(dev);

	guard(mutex)(&npu->lock);
	return sysfs_emit(buf, "%s\n", npu->powered ? "on" : "off");
}

static ssize_t pwr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct npu *npu = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	if (enable) {
		ret = npu_power_on(npu);
		if (ret)
			return ret;
		npu->manual_power = true;
	} else {
		npu->manual_power = false;
		npu_power_off(npu);
	}
	return count;
}
static DEVICE_ATTR_RW(pwr);

static ssize_t fw_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct npu *npu = dev_get_drvdata(dev);

	guard(mutex)(&npu->lock);
	return sysfs_emit(buf, "%s\n", npu->running ? "on" : "off");
}

static ssize_t fw_state_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct npu *npu = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	ret = npu_set_fw(npu, enable);
	return ret ?: count;
}
static DEVICE_ATTR_RW(fw_state);

static ssize_t perf_mode_override_show(struct device *dev, struct device_attribute *attr,
				       char *buf)
{
	struct npu *npu = dev_get_drvdata(dev);

	guard(mutex)(&npu->lock);
	return sysfs_emit(buf, "%u\n", npu->override);
}

static ssize_t perf_mode_override_store(struct device *dev, struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct npu *npu = dev_get_drvdata(dev);
	u32 value;
	int ret;

	ret = kstrtou32(buf, 10, &value);
	if (ret)
		return ret;
	if (value > npu->num_levels)
		return -EINVAL;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	npu->override = value;
	ret = npu_update_level(npu);
	return ret ?: count;
}
static DEVICE_ATTR_RW(perf_mode_override);

static ssize_t dcvs_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct npu *npu = dev_get_drvdata(dev);

	guard(mutex)(&npu->lock);
	return sysfs_emit(buf, "%u\n", npu->dcvs_mode);
}

static ssize_t dcvs_mode_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct npu *npu = dev_get_drvdata(dev);
	u32 value;
	int ret;

	ret = kstrtou32(buf, 10, &value);
	if (ret)
		return ret;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	ret = npu_set_dcvs(npu, value);
	return ret ?: count;
}
static DEVICE_ATTR_RW(dcvs_mode);

static ssize_t fw_unload_delay_ms_show(struct device *dev, struct device_attribute *attr,
				       char *buf)
{
	struct npu *npu = dev_get_drvdata(dev);

	guard(mutex)(&npu->lock);
	return sysfs_emit(buf, "%u\n", npu->unload_delay_ms);
}

static ssize_t fw_unload_delay_ms_store(struct device *dev, struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct npu *npu = dev_get_drvdata(dev);
	u32 value;
	int ret;

	ret = kstrtou32(buf, 10, &value);
	if (ret)
		return ret;

	guard(mutex)(&npu->lock);
	if (npu->removed)
		return -ENODEV;
	npu->unload_delay_ms = value;
	return count;
}
static DEVICE_ATTR_RW(fw_unload_delay_ms);

static struct attribute *npu_attrs[] = {
	&dev_attr_caps.attr,
	&dev_attr_pwr.attr,
	&dev_attr_fw_state.attr,
	&dev_attr_perf_mode_override.attr,
	&dev_attr_dcvs_mode.attr,
	&dev_attr_fw_unload_delay_ms.attr,
	NULL,
};
ATTRIBUTE_GROUPS(npu);

static const struct class npu_class = {
	.name = "npu",
	.dev_groups = npu_groups,
};

static void npu_release_node(struct device *dev)
{
	struct npu *npu = container_of(dev, struct npu, node);

	kfree(npu);
}

static void npu_put_node(void *data)
{
	put_device(data);
}

static int npu_register(struct npu *npu)
{
	struct device *node = &npu->node;
	int ret;

	node->class = &npu_class;
	dev_set_drvdata(node, npu);
	ret = dev_set_name(node, "msm_npu");
	if (ret)
		return ret;
	ret = class_register(&npu_class);
	if (ret)
		return ret;
	ret = alloc_chrdev_region(&node->devt, 0, 1, dev_name(node));
	if (ret)
		goto unregister;

	cdev_init(&npu->cdev, &npu_fops);
	npu->cdev.owner = THIS_MODULE;
	scoped_guard(mutex, &npu->lock) {
		ret = cdev_device_add(&npu->cdev, node);
		if (!ret)
			npu->removed = false;
	}
	if (!ret)
		return 0;

	unregister_chrdev_region(node->devt, 1);
unregister:
	class_unregister(&npu_class);
	return ret;
}

static int npu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iommu_domain *domain;
	struct resource *res;
	struct npu *npu;
	int ret;

	/* Never hand physical addresses to the firmware without its context. */
	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !iommu_is_dma_domain(domain))
		return dev_err_probe(dev, -ENODEV, "no NPU DMA domain\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	dma_set_max_seg_size(dev, DMA_BIT_MASK(32));

	npu = kzalloc_obj(*npu);
	if (!npu)
		return -ENOMEM;
	device_initialize(&npu->node);
	npu->node.release = npu_release_node;
	ret = devm_add_action_or_reset(dev, npu_put_node, &npu->node);
	if (ret)
		return ret;

	npu->dev = dev;
	npu->removed = true;
	mutex_init(&npu->lock);
	INIT_LIST_HEAD(&npu->clients);
	npu->cmd = devm_kzalloc(dev, SZ_4K, GFP_KERNEL);
	npu->reply = devm_kzalloc(dev, SZ_4K, GFP_KERNEL);
	npu->rx = devm_kzalloc(dev, SZ_4K, GFP_KERNEL);
	if (!npu->cmd || !npu->reply || !npu->rx)
		return -ENOMEM;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "tcm");
	if (!res || resource_size(res) < NPU_IPC_OFFSET + SZ_16K + SZ_4K)
		return -EINVAL;
	npu->tcm = devm_ioremap_resource(dev, res);
	if (IS_ERR(npu->tcm))
		return PTR_ERR(npu->tcm);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "core");
	if (!res || resource_size(res) < SZ_64K)
		return -EINVAL;
	npu->core = devm_ioremap_resource(dev, res);
	if (IS_ERR(npu->core))
		return PTR_ERR(npu->core);

	ret = npu_power_init(pdev, npu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot initialize power resources\n");
	ret = npu_ipc_request(pdev, npu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register NPU interrupts\n");
	ret = npu_rm_register(npu);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register CDSP client\n");

	platform_set_drvdata(pdev, npu);
	ret = npu_register(npu);
	if (ret)
		npu_rm_unregister(npu);
	return ret;
}

static void npu_shutdown(struct platform_device *pdev)
{
	struct npu *npu = platform_get_drvdata(pdev);

	/* Wake a waiting client before attempting to take the transaction lock. */
	scoped_guard(spinlock_irqsave, &npu->ipc_lock) {
		npu->stopping = true;
		if (npu->expected) {
			WRITE_ONCE(npu->failed, true);
			npu->expected = 0;
			complete(&npu->done);
		}
	}

	scoped_guard(mutex, &npu->lock) {
		if (npu->removed)
			return;

		npu->removed = true;
		if (npu->users > npu->manual_fw)
			npu_abort(npu);
		npu_clients_remove(npu);
		npu_power_shutdown(npu);
	}
	cancel_delayed_work_sync(&npu->unload_work);
}

static void npu_remove(struct platform_device *pdev)
{
	struct npu *npu = platform_get_drvdata(pdev);

	cdev_device_del(&npu->cdev, &npu->node);
	unregister_chrdev_region(npu->node.devt, 1);
	class_unregister(&npu_class);
	npu_shutdown(pdev);
	npu_rm_unregister(npu);
}

static const struct of_device_id npu_match[] = {
	{ .compatible = "qcom,sm8150-npu" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, npu_match);

static struct platform_driver npu_driver = {
	.probe = npu_probe,
	.remove = npu_remove,
	.shutdown = npu_shutdown,
	.driver = {
		.name = "sm8150-npu",
		.of_match_table = npu_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(npu_driver);

MODULE_DESCRIPTION("Qualcomm SM8150 neural processing unit");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
