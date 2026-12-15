// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm Titan175 FD501 face detection engine. */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pstore_ram.h>
#include <linux/reset.h>

#include "camss-fd.h"

#define FD_CONTROL		0x000
#define FD_RESULT_COUNT		0x004
#define FD_RESULT_ADDR		0x020
#define FD_IMAGE_ADDR		0x024
#define FD_WORK_ADDR		0x028
#define FD_READOUT_MODE		0x034
#define FD_CORE_VERSION		0x038
#define FD_RESULTS		0x400
#define FD_RAW_RESULTS		0x800

#define FD_WRAPPER_VERSION	0x000
#define FD_CGC_DISABLE		0x004
#define FD_HW_STOP		0x008
#define FD_SW_RESET		0x010
#define FD_VBIF_REQ_PRIORITY	0x020
#define FD_VBIF_PRIORITY_LEVEL	0x024
#define FD_IRQ_MASK		0x050
#define FD_IRQ_STATUS		0x054
#define FD_IRQ_CLEAR		0x058

#define FD_IRQ_FRAME_DONE	BIT(0)
#define FD_IRQ_HALT_DONE	BIT(1)
#define FD_IRQ_RESET_DONE	BIT(2)
#define FD_IRQ_ALL		GENMASK(2, 0)
#define FD_COUNT_MASK		GENMASK(5, 0)
#define FD_DEFAULT_BW		7200000
#define FD_TIMEOUT_MS		750

const u32 camss_fd_settings[CAMSS_FD_SETTINGS] = {
	[CAMSS_FD_CONDITION] = 0x08,
	[CAMSS_FD_REGION_X] = 0x0c,
	[CAMSS_FD_REGION_Y] = 0x10,
	[CAMSS_FD_THRESHOLD] = 0x1c,
	[CAMSS_FD_IMAGE] = 0x2c,
	[CAMSS_FD_STRIDE] = 0x30,
	[CAMSS_FD_WIDTH] = 0x14,
	[CAMSS_FD_HEIGHT] = 0x18,
};

struct camss_fd {
	struct device *dev;
	void __iomem *core;
	void __iomem *wrapper;
	struct clk_bulk_data clocks[4];
	struct clk *core_clock;
	struct icc_path *axi;
	struct reset_control *reset;
	struct completion done;
	/* Serialize frame programming and IRQ completion ownership. */
	struct mutex lock;
	unsigned long default_clock;
	struct camss_fd_caps hw_version;
	int irq;
	bool hw_version_valid;
	bool failed;
};

struct camss_fd *camss_fd_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct device_node *node;
	struct camss_fd *fd;

	node = of_parse_phandle(consumer->of_node, "qcom,fd", 0);
	if (!node)
		return NULL;

	if (!of_device_is_compatible(node, "qcom,sm8150-cam-fd")) {
		of_node_put(node);
		return ERR_PTR(-EINVAL);
	}

	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	device_lock(&pdev->dev);
	if (!device_is_bound(&pdev->dev))
		fd = ERR_PTR(-EPROBE_DEFER);
	else if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		fd = ERR_PTR(-ENODEV);
	else
		fd = platform_get_drvdata(pdev);
	device_unlock(&pdev->dev);
	platform_device_put(pdev);

	return fd;
}

struct device *camss_fd_dma_device(struct camss_fd *fd)
{
	return fd ? fd->dev : NULL;
}

static irqreturn_t camss_fd_irq(int irq, void *data)
{
	struct camss_fd *fd = data;
	u32 status = readl(fd->wrapper + FD_IRQ_STATUS) & FD_IRQ_ALL;
	u32 mask = readl(fd->wrapper + FD_IRQ_MASK);

	if (!status)
		return IRQ_NONE;

	writel(status, fd->wrapper + FD_IRQ_CLEAR);
	readl(fd->wrapper + FD_IRQ_STATUS);
	if (status & mask)
		complete(&fd->done);

	return IRQ_HANDLED;
}

static void camss_fd_arm(struct camss_fd *fd, u32 mask)
{
	/* FD501 accepts one enabled IRQ source at a time. */
	writel(0, fd->wrapper + FD_IRQ_MASK);
	readl(fd->wrapper + FD_IRQ_MASK);
	synchronize_irq(fd->irq);
	writel(FD_IRQ_ALL, fd->wrapper + FD_IRQ_CLEAR);
	reinit_completion(&fd->done);
	writel(mask, fd->wrapper + FD_IRQ_MASK);
}

static int camss_fd_halt_reset(struct camss_fd *fd)
{
	unsigned long timeout = msecs_to_jiffies(FD_TIMEOUT_MS);
	bool halted, reset;

	writel(1, fd->wrapper + FD_CGC_DISABLE);
	camss_fd_arm(fd, FD_IRQ_HALT_DONE);
	writel(1, fd->wrapper + FD_HW_STOP);
	halted = wait_for_completion_timeout(&fd->done, timeout);

	writel(1, fd->core + FD_CONTROL);
	camss_fd_arm(fd, FD_IRQ_RESET_DONE);
	writel(1, fd->wrapper + FD_SW_RESET);
	reset = wait_for_completion_timeout(&fd->done, timeout);
	writel(0, fd->wrapper + FD_CGC_DISABLE);

	return halted && reset ? 0 : -ETIMEDOUT;
}

static int camss_fd_wait_frame(struct camss_fd *fd, const bool *cancelled)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(FD_TIMEOUT_MS);

	do {
		if (READ_ONCE(*cancelled))
			return -ECANCELED;
		if (wait_for_completion_timeout(&fd->done, msecs_to_jiffies(20)))
			return 0;
	} while (time_before(jiffies, deadline));

	return -ETIMEDOUT;
}

static void camss_fd_read_results(struct camss_fd *fd, struct camss_fd_results *results,
				  __le32 *raw)
{
	u32 count = readl(fd->core + FD_RESULT_COUNT);
	unsigned int i, j;
	u32 faces = min_t(u32, count & FD_COUNT_MASK, CAMSS_FD_MAX_FACES);

	memset(results, 0, sizeof(*results));
	results->count = cpu_to_le32((count & ~FD_COUNT_MASK) | faces);
	for (i = 0; i < faces; i++)
		for (j = 0; j < CAMSS_FD_FACE_WORDS; j++)
			results->faces[i][j] =
				cpu_to_le32(readl(fd->core + FD_RESULTS +
						 sizeof(u32) * (i * CAMSS_FD_FACE_WORDS + j)));

	if (raw)
		for (i = 0; i < CAMSS_FD_RAW_WORDS; i++)
			raw[i] = cpu_to_le32(readl(fd->core + FD_RAW_RESULTS + sizeof(u32) * i));
}

int camss_fd_get_caps(struct camss_fd *fd, struct camss_fd_caps *caps)
{
	int ret;

	guard(mutex)(&fd->lock);
	if (fd->failed)
		return -EIO;
	if (fd->hw_version_valid) {
		*caps = fd->hw_version;
		return 0;
	}

	ret = pm_runtime_resume_and_get(fd->dev);
	if (ret < 0)
		return ret;

	fd->hw_version.core = readl(fd->core + FD_CORE_VERSION);
	fd->hw_version.wrapper = readl(fd->wrapper + FD_WRAPPER_VERSION);
	fd->hw_version_valid = true;
	*caps = fd->hw_version;
	pm_runtime_mark_last_busy(fd->dev);
	pm_runtime_put_autosuspend(fd->dev);

	return 0;
}

int camss_fd_process(struct camss_fd *fd, const struct camss_fd_frame *frame,
		     const bool *cancelled, struct camss_fd_results *results, __le32 *raw)
{
	u32 bw = Bps_to_icc(frame->bandwidth ?: FD_DEFAULT_BW);
	unsigned int i;
	int ret;

	guard(mutex)(&fd->lock);
	if (fd->failed)
		return -EIO;
	if (READ_ONCE(*cancelled))
		return -ECANCELED;

	ret = pm_runtime_resume_and_get(fd->dev);
	if (ret < 0)
		return ret;

	ret = clk_set_rate(fd->core_clock, frame->clock ?: fd->default_clock);
	if (ret)
		goto suspend;

	ret = icc_set_bw(fd->axi, bw, bw);
	if (ret)
		goto suspend;

	camss_fd_arm(fd, FD_IRQ_FRAME_DONE);
	writel(1, fd->core + FD_CONTROL);
	writel(0, fd->core + FD_CONTROL);
	writel(frame->output, fd->core + FD_RESULT_ADDR);
	writel(frame->input, fd->core + FD_IMAGE_ADDR);
	writel(frame->work, fd->core + FD_WORK_ADDR);
	writel(1, fd->core + FD_READOUT_MODE);
	for (i = 0; i < CAMSS_FD_SETTINGS; i++)
		writel(frame->settings[i], fd->core + camss_fd_settings[i]);
	writel(2, fd->core + FD_CONTROL);

	ret = camss_fd_wait_frame(fd, cancelled);
	if (ret) {
		if (camss_fd_halt_reset(fd) && reset_control_reset(fd->reset)) {
			fd->failed = true;
			dev_err(fd->dev, "face detection reset failed\n");
		}
	} else {
		/* FD501 requires register readout for valid results in RO mode. */
		camss_fd_read_results(fd, results, raw);
	}

suspend:
	pm_runtime_mark_last_busy(fd->dev);
	pm_runtime_put_autosuspend(fd->dev);

	return ret;
}

static int camss_fd_runtime_resume(struct device *dev)
{
	struct camss_fd *fd = dev_get_drvdata(dev);
	int ret;

	ramoops_boot_progress("CAM fd resume\n");
	ret = icc_set_bw(fd->axi, Bps_to_icc(FD_DEFAULT_BW), Bps_to_icc(FD_DEFAULT_BW));
	ramoops_boot_progress("CAM fd bandwidth %d\n", ret);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(fd->clocks), fd->clocks);
	ramoops_boot_progress("CAM fd clocks %d\n", ret);
	if (ret)
		goto drop_bw;

	ret = reset_control_reset(fd->reset);
	ramoops_boot_progress("CAM fd block reset %d\n", ret);
	if (ret)
		goto disable_clocks;

	writel(0, fd->wrapper + FD_IRQ_MASK);
	writel(FD_IRQ_ALL, fd->wrapper + FD_IRQ_CLEAR);
	readl(fd->wrapper + FD_IRQ_STATUS);
	enable_irq(fd->irq);

	ret = camss_fd_halt_reset(fd);
	ramoops_boot_progress("CAM fd halt %d\n", ret);
	if (ret) {
		disable_irq(fd->irq);
		goto disable_clocks;
	}

	writel(4, fd->wrapper + FD_VBIF_REQ_PRIORITY);
	writel(4, fd->wrapper + FD_VBIF_PRIORITY_LEVEL);

	return 0;

disable_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(fd->clocks), fd->clocks);
drop_bw:
	icc_set_bw(fd->axi, 0, 0);
	return ret;
}

static int camss_fd_runtime_suspend(struct device *dev)
{
	struct camss_fd *fd = dev_get_drvdata(dev);

	writel(0, fd->wrapper + FD_IRQ_MASK);
	readl(fd->wrapper + FD_IRQ_MASK);
	disable_irq(fd->irq);
	clk_bulk_disable_unprepare(ARRAY_SIZE(fd->clocks), fd->clocks);
	icc_set_bw(fd->axi, 0, 0);

	return 0;
}

static int camss_fd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct camss_fd *fd;
	int ret;

	if (!domain || !iommu_is_dma_domain(domain))
		return dev_err_probe(dev, -ENODEV, "FD requires translated DMA\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	fd = devm_kzalloc(dev, sizeof(*fd), GFP_KERNEL);
	if (!fd)
		return -ENOMEM;

	fd->dev = dev;
	mutex_init(&fd->lock);
	init_completion(&fd->done);
	platform_set_drvdata(pdev, fd);

	fd->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(fd->core))
		return PTR_ERR(fd->core);
	fd->wrapper = devm_platform_ioremap_resource_byname(pdev, "wrapper");
	if (IS_ERR(fd->wrapper))
		return PTR_ERR(fd->wrapper);

	fd->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(fd->reset))
		return PTR_ERR(fd->reset);

	/* Power the camera fabric before the local branches. */
	fd->clocks[0].id = "ahb";
	fd->clocks[1].id = "camnoc";
	fd->clocks[2].id = "core";
	fd->clocks[3].id = "uar";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(fd->clocks), fd->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get FD clocks\n");
	fd->core_clock = fd->clocks[2].clk;
	fd->default_clock = clk_get_rate(fd->core_clock);

	fd->axi = devm_of_icc_get(dev, "axi");
	if (IS_ERR(fd->axi))
		return PTR_ERR(fd->axi);

	fd->irq = platform_get_irq(pdev, 0);
	if (fd->irq < 0)
		return fd->irq;
	ret = devm_request_irq(dev, fd->irq, camss_fd_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), fd);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	return devm_pm_runtime_enable(dev);
}

static const struct dev_pm_ops camss_fd_pm_ops = {
	RUNTIME_PM_OPS(camss_fd_runtime_suspend, camss_fd_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id camss_fd_of_match[] = {
	{ .compatible = "qcom,sm8150-cam-fd" },
	{ .compatible = "" }
};

static struct platform_driver camss_fd_driver = {
	.probe = camss_fd_probe,
	.driver = {
		.name = "qcom-sm8150-cam-fd",
		.of_match_table = camss_fd_of_match,
		.pm = pm_ptr(&camss_fd_pm_ops),
	},
};
builtin_platform_driver(camss_fd_driver);
