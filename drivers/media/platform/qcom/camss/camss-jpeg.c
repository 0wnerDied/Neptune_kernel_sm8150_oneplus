// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM8150 JPEG encoder and scaler. */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pstore_ram.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include "camss-jpeg.h"

#define JPEG_RESET_CMD			0x008
#define JPEG_ENCODE_SIZE		0x180
#define JPEG_ENCODE_SIZE_MASK		GENMASK(28, 0)
#define JPEG_RESET_TIMEOUT_MS		500
#define JPEG_JOB_TIMEOUT_MS		1500
#define JPEG_AXI_BW			640000

#define JPEG_DMA_CORE_CFG		0x018
#define JPEG_DMA_FE_CFG			0x02c
#define JPEG_DMA_FE_ADDRESS		0x034
#define JPEG_DMA_FE_SIZE		0x044
#define JPEG_DMA_FE_STRIDE		0x048
#define JPEG_DMA_FE_H_INIT		0x04c
#define JPEG_DMA_FE_H_INIT_INT		0x050
#define JPEG_DMA_FE_V_INIT		0x054
#define JPEG_DMA_FE_V_INIT_INT		0x058
#define JPEG_DMA_WE_CFG			0x0b8
#define JPEG_DMA_WE_ADDRESS		0x0bc
#define JPEG_DMA_WE_SIZE		0x0c4
#define JPEG_DMA_WE_STRIDE		0x0c8
#define JPEG_DMA_WE_BLOCKS		0x0cc
#define JPEG_DMA_WE_H_STEP		0x0d0
#define JPEG_DMA_WE_V_STEP		0x0d4
#define JPEG_DMA_WE_INIT		0x0d8
#define JPEG_DMA_SCALE_CFG		0x188
#define JPEG_DMA_SCALE_H_STEP		0x194
#define JPEG_DMA_SCALE_V_STEP		0x19c

#define JPEG_DMA_SCALE_ONE		BIT(21)
#define JPEG_DMA_CORE_BASE		(BIT(19) | BIT(6) | BIT(2) | BIT(0))
#define JPEG_DMA_CORE_SCALE		BIT(4)
#define JPEG_DMA_FE_CHROMA		(3 << 19)
#define JPEG_DMA_FE_QOS			(BIT(25) | BIT(21) | 0xf)
#define JPEG_DMA_WE_QOS			(BIT(8) | BIT(7) | 0xf)
#define JPEG_DMA_CLEAR_QUEUES		0x330

struct camss_jpeg_registers {
	const char *name;
	u16 irq_mask;
	u16 irq_clear;
	u16 irq_status;
	u16 command;
	u32 reset;
	u32 halt;
	u32 irq_reset;
	u32 irq_halt;
	u32 irq_error;
};

static const struct camss_jpeg_registers camss_jpeg_regs[] = {
	[CAMSS_JPEG_ENCODER] = {
		.name = "encoder",
		.irq_mask = 0x18,
		.irq_clear = 0x1c,
		.irq_status = 0x20,
		.command = 0x10,
		.reset = 0x32093,
		.halt = 2,
		.irq_reset = BIT(28),
		.irq_halt = BIT(27),
		.irq_error = BIT(3) | BIT(11) | GENMASK(26, 19) | BIT(29),
	},
	[CAMSS_JPEG_DMA] = {
		.name = "dma",
		.irq_mask = 0x0c,
		.irq_clear = 0x14,
		.irq_status = 0x10,
		.command = 0x1c,
		.reset = 0x32083,
		.halt = 4,
		.irq_reset = BIT(10),
		.irq_halt = BIT(9),
	},
};

struct camss_jpeg_hw {
	const struct camss_jpeg_registers *regs;
	void __iomem *base;
	struct completion irq_done;
	u32 expected;
	u32 status;
	int irq;
};

struct camss_jpeg {
	struct device *dev;
	struct reset_control *reset;
	struct clk_bulk_data clocks[2];
	struct icc_path *axi;
	struct camss_jpeg_hw engines[CAMSS_JPEG_ENGINES];
	/* The encoder and scaler share the clock and reset. */
	struct mutex lock;
};

static irqreturn_t camss_jpeg_irq(int irq, void *data)
{
	struct camss_jpeg_hw *hw = data;
	const struct camss_jpeg_registers *regs = hw->regs;
	u32 status = readl(hw->base + regs->irq_status);

	if (!status)
		return IRQ_NONE;

	writel(status, hw->base + regs->irq_clear);
	if (status & READ_ONCE(hw->expected)) {
		writel(0, hw->base + regs->irq_mask);
		hw->status = status;
		complete(&hw->irq_done);
	}

	return IRQ_HANDLED;
}

static void camss_jpeg_arm_irq(struct camss_jpeg_hw *hw, u32 mask)
{
	const struct camss_jpeg_registers *regs = hw->regs;

	writel(0, hw->base + regs->irq_mask);
	writel(U32_MAX, hw->base + regs->irq_clear);
	synchronize_irq(hw->irq);
	reinit_completion(&hw->irq_done);
	WRITE_ONCE(hw->expected, mask);
	/* Titan 175 enables all sources and selects the ACK by command state. */
	writel(U32_MAX, hw->base + regs->irq_mask);
}

static int camss_jpeg_wait(struct camss_jpeg_hw *hw, u32 wanted,
			  unsigned int timeout_ms, const bool *cancelled)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	const struct camss_jpeg_registers *regs = hw->regs;
	u32 status;

	do {
		if (cancelled && READ_ONCE(*cancelled))
			return -ECANCELED;
		if (wait_for_completion_timeout(&hw->irq_done, msecs_to_jiffies(4))) {
			status = hw->status;
			goto done;
		}

		/* A command can latch its ACK before the interrupt reaches the GIC. */
		status = readl(hw->base + regs->irq_status);
		if (status & READ_ONCE(hw->expected)) {
			writel(0, hw->base + regs->irq_mask);
			synchronize_irq(hw->irq);
			if (try_wait_for_completion(&hw->irq_done))
				status |= hw->status;
			writel(status, hw->base + regs->irq_clear);
			goto done;
		}
	} while (time_before(jiffies, deadline));

	pr_warn_ratelimited("camss: JPEG %s timeout wanted=%#x status=%#x mask=%#x version=%#x\n",
			    hw->regs->name, wanted, readl(hw->base + hw->regs->irq_status),
			    readl(hw->base + hw->regs->irq_mask), readl(hw->base));
	return -ETIMEDOUT;

done:
	return (status & wanted) && !(status & regs->irq_error) ? 0 : -EIO;
}

static int camss_jpeg_hw_reset(struct camss_jpeg_hw *hw)
{
	camss_jpeg_arm_irq(hw, hw->regs->irq_reset);
	writel(hw->regs->reset, hw->base + JPEG_RESET_CMD);

	return camss_jpeg_wait(hw, hw->regs->irq_reset, JPEG_RESET_TIMEOUT_MS, NULL);
}

static int camss_jpeg_start(struct camss_jpeg_hw *hw, const bool *cancelled)
{
	camss_jpeg_arm_irq(hw, BIT(0) | hw->regs->irq_error);
	writel(1, hw->base + hw->regs->command);

	return camss_jpeg_wait(hw, BIT(0), JPEG_JOB_TIMEOUT_MS, cancelled);
}

static void camss_jpeg_quiesce(struct camss_jpeg *jpeg, struct camss_jpeg_hw *hw)
{
	camss_jpeg_arm_irq(hw, hw->regs->irq_halt);
	writel(hw->regs->halt, hw->base + hw->regs->command);
	if (camss_jpeg_wait(hw, hw->regs->irq_halt, JPEG_RESET_TIMEOUT_MS, NULL) &&
	    reset_control_reset(jpeg->reset))
		dev_err(jpeg->dev, "cannot reset JPEG after failed transfer\n");
}

static int camss_jpeg_encode(struct camss_jpeg_hw *hw,
			     const struct camss_jpeg_frame *frame,
			     const bool *cancelled, u32 *size)
{
	unsigned int i;
	int ret;

	for (i = 0; i < frame->num_writes; i++)
		writel(frame->writes[i].value, hw->base + frame->writes[i].reg);

	ret = camss_jpeg_start(hw, cancelled);
	if (ret)
		return ret;

	*size = readl(hw->base + JPEG_ENCODE_SIZE) & JPEG_ENCODE_SIZE_MASK;
	if (!*size || *size > frame->output_limit)
		return -EIO;

	return 0;
}

static int camss_jpeg_scale_plane(struct camss_jpeg_hw *hw,
				  const struct camss_jpeg_plane *in,
				  const struct camss_jpeg_plane *out,
				  bool chroma, const bool *cancelled)
{
	void __iomem *base = hw->base;
	u32 scale_h, scale_v, block, block_field, blocks, last;
	bool hscale, vscale;

	scale_h = div_u64((u64)in->width * JPEG_DMA_SCALE_ONE, out->width);
	scale_v = div_u64((u64)in->height * JPEG_DMA_SCALE_ONE, out->height);
	hscale = scale_h != JPEG_DMA_SCALE_ONE;
	vscale = scale_v != JPEG_DMA_SCALE_ONE;

	/* The scaler reduces its maximum fetch block as the ratio increases. */
	if (scale_h <= 0x3c0000)
		block_field = 4;
	else if (scale_h <= 0x7c0000)
		block_field = 3;
	else if (scale_h <= 0xfc0000)
		block_field = 2;
	else if (scale_h <= 0x1fc0000)
		block_field = 1;
	else
		block_field = 0;
	block = 16 << block_field;
	blocks = DIV_ROUND_UP(out->width, block);
	last = out->width - (blocks - 1) * block;

	writel(JPEG_DMA_CLEAR_QUEUES, base + hw->regs->command);
	writel(JPEG_DMA_CORE_BASE | ((hscale || vscale) ? JPEG_DMA_CORE_SCALE : 0),
	       base + JPEG_DMA_CORE_CFG);
	writel(JPEG_DMA_FE_QOS | (block_field << 4) | (chroma ? JPEG_DMA_FE_CHROMA : 0),
	       base + JPEG_DMA_FE_CFG);
	writel(in->address, base + JPEG_DMA_FE_ADDRESS);
	writel(((in->height + in->y - 1) << 16) | (in->width + in->x - 1),
	       base + JPEG_DMA_FE_SIZE);
	writel(in->stride, base + JPEG_DMA_FE_STRIDE);
	writel(0, base + JPEG_DMA_FE_H_INIT);
	writel(chroma ? in->x / 2 : in->x, base + JPEG_DMA_FE_H_INIT_INT);
	writel(0, base + JPEG_DMA_FE_V_INIT);
	writel(in->y, base + JPEG_DMA_FE_V_INIT_INT);

	writel(JPEG_DMA_WE_QOS, base + JPEG_DMA_WE_CFG);
	writel(out->address, base + JPEG_DMA_WE_ADDRESS);
	writel((out->height << 16) | out->width, base + JPEG_DMA_WE_SIZE);
	writel(out->stride, base + JPEG_DMA_WE_STRIDE);
	writel(((blocks - 1) << 16) | (out->height - 1), base + JPEG_DMA_WE_BLOCKS);
	writel(((last - 1) << 16) | (block - 1), base + JPEG_DMA_WE_H_STEP);
	writel(0, base + JPEG_DMA_WE_V_STEP);
	writel(0, base + JPEG_DMA_WE_INIT);

	writel((hscale << 4) | (vscale << 5), base + JPEG_DMA_SCALE_CFG);
	writel(scale_h, base + JPEG_DMA_SCALE_H_STEP);
	writel(scale_v, base + JPEG_DMA_SCALE_V_STEP);

	return camss_jpeg_start(hw, cancelled);
}

static int camss_jpeg_scale(struct camss_jpeg_hw *hw,
			    const struct camss_jpeg_frame *frame,
			    const bool *cancelled, u32 *size)
{
	unsigned int i;
	int ret;

	*size = 0;
	for (i = 0; i < frame->num_inputs; i++) {
		const struct camss_jpeg_plane *out = &frame->output[i];

		if (READ_ONCE(*cancelled))
			return -ECANCELED;

		ret = camss_jpeg_scale_plane(hw, &frame->input[i], out, i == 1,
					     cancelled);
		if (ret)
			return ret;

		*size += out->width * out->height;
	}

	return 0;
}

int camss_jpeg_run(struct camss_jpeg *jpeg, enum camss_jpeg_engine kind,
		  const struct camss_jpeg_frame *frame, const bool *cancelled,
		  u32 *size)
{
	struct camss_jpeg_hw *hw = &jpeg->engines[kind];
	int ret;

	guard(mutex)(&jpeg->lock);
	if (READ_ONCE(*cancelled))
		return -ECANCELED;

	ret = pm_runtime_resume_and_get(jpeg->dev);
	if (ret < 0)
		return ret;

	enable_irq(hw->irq);
	ret = camss_jpeg_hw_reset(hw);
	if (!ret) {
		if (kind == CAMSS_JPEG_ENCODER)
			ret = camss_jpeg_encode(hw, frame, cancelled, size);
		else
			ret = camss_jpeg_scale(hw, frame, cancelled, size);
	}
	if (ret)
		camss_jpeg_quiesce(jpeg, hw);

	writel(0, hw->base + hw->regs->irq_mask);
	writel(U32_MAX, hw->base + hw->regs->irq_clear);
	disable_irq(hw->irq);

	pm_runtime_mark_last_busy(jpeg->dev);
	pm_runtime_put_autosuspend(jpeg->dev);

	return ret;
}

static int camss_jpeg_runtime_resume(struct device *dev)
{
	struct camss_jpeg *jpeg = dev_get_drvdata(dev);
	int ret;

	ramoops_boot_progress("CAM jpeg resume\n");
	ret = icc_set_bw(jpeg->axi, JPEG_AXI_BW, JPEG_AXI_BW);
	ramoops_boot_progress("CAM jpeg bandwidth %d\n", ret);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(jpeg->clocks), jpeg->clocks);
	ramoops_boot_progress("CAM jpeg clocks %d\n", ret);
	if (ret)
		icc_set_bw(jpeg->axi, 0, 0);

	return ret;
}

static int camss_jpeg_runtime_suspend(struct device *dev)
{
	struct camss_jpeg *jpeg = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(jpeg->clocks), jpeg->clocks);
	icc_set_bw(jpeg->axi, 0, 0);

	return 0;
}

struct camss_jpeg *camss_jpeg_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct camss_jpeg *jpeg;
	struct device_node *node;

	node = of_parse_phandle(consumer->of_node, "qcom,jpeg", 0);
	if (!node)
		return NULL;

	if (!of_device_is_compatible(node, "qcom,sm8150-cam-jpeg")) {
		of_node_put(node);
		return ERR_PTR(-EINVAL);
	}

	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	device_lock(&pdev->dev);
	if (!device_is_bound(&pdev->dev))
		jpeg = ERR_PTR(-EPROBE_DEFER);
	else if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		jpeg = ERR_PTR(-ENODEV);
	else
		jpeg = platform_get_drvdata(pdev);
	device_unlock(&pdev->dev);
	platform_device_put(pdev);

	return jpeg;
}

struct device *camss_jpeg_dma_device(struct camss_jpeg *jpeg)
{
	return jpeg ? jpeg->dev : NULL;
}

static int camss_jpeg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camss_jpeg *jpeg;
	unsigned int i;
	int ret;

	jpeg = devm_kzalloc(dev, sizeof(*jpeg), GFP_KERNEL);
	if (!jpeg)
		return -ENOMEM;

	jpeg->dev = dev;
	mutex_init(&jpeg->lock);
	platform_set_drvdata(pdev, jpeg);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "cannot set JPEG DMA mask\n");

	jpeg->clocks[0].id = "ahb";
	jpeg->clocks[1].id = "jpeg";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(jpeg->clocks), jpeg->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get JPEG clocks\n");

	jpeg->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(jpeg->reset))
		return dev_err_probe(dev, PTR_ERR(jpeg->reset), "cannot get JPEG reset\n");

	jpeg->axi = devm_of_icc_get(dev, "axi");
	if (IS_ERR(jpeg->axi))
		return dev_err_probe(dev, PTR_ERR(jpeg->axi), "cannot get JPEG interconnect\n");

	for (i = 0; i < ARRAY_SIZE(jpeg->engines); i++) {
		struct camss_jpeg_hw *hw = &jpeg->engines[i];

		hw->regs = &camss_jpeg_regs[i];
		init_completion(&hw->irq_done);
		hw->base = devm_platform_ioremap_resource_byname(pdev, hw->regs->name);
		if (IS_ERR(hw->base))
			return PTR_ERR(hw->base);

		hw->irq = platform_get_irq_byname(pdev, hw->regs->name);
		if (hw->irq < 0)
			return hw->irq;

		ret = devm_request_irq(dev, hw->irq, camss_jpeg_irq, IRQF_NO_AUTOEN,
				       hw->regs->name, hw);
		if (ret)
			return dev_err_probe(dev, ret, "cannot request JPEG interrupt\n");
	}

	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	return devm_pm_runtime_enable(dev);
}

static const struct dev_pm_ops camss_jpeg_pm_ops = {
	RUNTIME_PM_OPS(camss_jpeg_runtime_suspend, camss_jpeg_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id camss_jpeg_of_match[] = {
	{ .compatible = "qcom,sm8150-cam-jpeg" },
	{ .compatible = "" }
};

static struct platform_driver camss_jpeg_driver = {
	.probe = camss_jpeg_probe,
	.driver = {
		.name = "qcom-sm8150-cam-jpeg",
		.of_match_table = camss_jpeg_of_match,
		.pm = pm_ptr(&camss_jpeg_pm_ops),
	},
};
builtin_platform_driver(camss_jpeg_driver);
