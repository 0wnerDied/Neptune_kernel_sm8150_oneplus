// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm Titan 175 LRME 1.0 motion estimation engine. */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pstore_ram.h>
#include <linux/reset.h>

#include "camss-lrme.h"

#define LRME_CLC_VERSION			0x000
#define LRME_RD_VERSION				0x200
#define LRME_RD_IRQ_MASK			0x210
#define LRME_RD_IRQ_CLEAR			0x214
#define LRME_RD_IRQ_CMD				0x218
#define LRME_RD_IRQ_STATUS			0x21c
#define LRME_RD_GO				0x220

#define LRME_RD_CLIENT(n)			(0x250 + (n) * 0xa0)
#define LRME_RD_CFG				0x00
#define LRME_RD_ADDRESS				0x08
#define LRME_RD_SIZE				0x0c
#define LRME_RD_STRIDE				0x10
#define LRME_RD_UNPACK				0x14

#define LRME_WR_VERSION				0x500
#define LRME_WR_COMPOSITE_MASK			0x510
#define LRME_WR_IRQ_MASK0			0x544
#define LRME_WR_IRQ_MASK1			0x548
#define LRME_WR_IRQ_CLEAR0			0x550
#define LRME_WR_IRQ_CLEAR1			0x554
#define LRME_WR_IRQ_STATUS0			0x55c
#define LRME_WR_IRQ_STATUS1			0x560
#define LRME_WR_IRQ_CMD				0x568
#define LRME_WR_UPDATE_DONE			BIT(1)

#define LRME_WR_CLIENT(n)			(0x700 + (n) * 0x100)
#define LRME_WR_CFG				0x08
#define LRME_WR_ADDRESS				0x14
#define LRME_WR_WIDTH				0x1c
#define LRME_WR_HEIGHT				0x20
#define LRME_WR_PACK				0x24
#define LRME_WR_STRIDE				0x28

#define LRME_TOP_VERSION			0x900
#define LRME_TITAN_VERSION			0x904
#define LRME_TOP_RESET				0x908
#define LRME_TOP_IRQ_STATUS			0x90c
#define LRME_TOP_IRQ_MASK			0x910
#define LRME_TOP_IRQ_CLEAR			0x914
#define LRME_TOP_IRQ_CMD			0x91c
#define LRME_TOP_RESET_DONE			BIT(0)
#define LRME_TOP_ERROR				BIT(3)
#define LRME_TOP_IDLE				BIT(4)
#define LRME_FRAME_DONE				(LRME_TOP_IDLE | LRME_WR_UPDATE_DONE)

#define LRME_TIMEOUT_MS				3000
#define LRME_AXI_BW_KBPS			7200

struct camss_lrme {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clocks[5];
	struct icc_path *axi;
	struct reset_control *reset;
	/* Serialize submission, recovery and reads of the powered engine. */
	struct mutex lock;
	struct completion reset_done;
	wait_queue_head_t wait;
	atomic_t events;
	u32 versions[CAMSS_LRME_VERSIONS];
	int irq;
	bool versions_valid;
};

struct camss_lrme *camss_lrme_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct camss_lrme *lrme;
	struct device_node *node;

	node = of_parse_phandle(consumer->of_node, "qcom,lrme", 0);
	if (!node)
		return NULL;

	if (!of_device_is_compatible(node, "qcom,sm8150-cam-lrme")) {
		of_node_put(node);
		return ERR_PTR(-EINVAL);
	}

	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	scoped_guard(device, &pdev->dev) {
		if (!device_is_bound(&pdev->dev))
			lrme = ERR_PTR(-EPROBE_DEFER);
		else if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
			lrme = ERR_PTR(-ENODEV);
		else
			lrme = platform_get_drvdata(pdev);
	}
	platform_device_put(pdev);

	return lrme;
}

struct device *camss_lrme_dma_device(struct camss_lrme *lrme)
{
	return lrme ? lrme->dev : NULL;
}

static unsigned int camss_lrme_ack(struct camss_lrme *lrme)
{
	void __iomem *base = lrme->base;
	u32 top = readl_relaxed(base + LRME_TOP_IRQ_STATUS);
	u32 rd = readl_relaxed(base + LRME_RD_IRQ_STATUS);
	u32 wr0 = readl_relaxed(base + LRME_WR_IRQ_STATUS0);
	u32 wr1 = readl_relaxed(base + LRME_WR_IRQ_STATUS1);
	u32 status = top & (LRME_TOP_RESET_DONE | LRME_TOP_IDLE | LRME_TOP_ERROR);

	writel_relaxed(top, base + LRME_TOP_IRQ_CLEAR);
	writel_relaxed(rd, base + LRME_RD_IRQ_CLEAR);
	writel_relaxed(wr0, base + LRME_WR_IRQ_CLEAR0);
	writel_relaxed(wr1, base + LRME_WR_IRQ_CLEAR1);
	writel_relaxed(1, base + LRME_TOP_IRQ_CMD);
	writel_relaxed(1, base + LRME_WR_IRQ_CMD);
	writel_relaxed(1, base + LRME_RD_IRQ_CMD);

	return status | (wr0 & LRME_WR_UPDATE_DONE);
}

static irqreturn_t camss_lrme_irq(int irq, void *data)
{
	struct camss_lrme *lrme = data;
	u32 events = camss_lrme_ack(lrme);

	if (events & LRME_TOP_RESET_DONE)
		complete(&lrme->reset_done);

	atomic_or(events, &lrme->events);
	wake_up(&lrme->wait);

	return IRQ_HANDLED;
}

static void camss_lrme_irq_mask(struct camss_lrme *lrme, bool enable)
{
	void __iomem *base = lrme->base;

	writel_relaxed(enable ? 0xffff : 0, base + LRME_TOP_IRQ_MASK);
	writel_relaxed(enable ? 0xfffff : 0, base + LRME_RD_IRQ_MASK);
	writel_relaxed(enable ? 0xfffff : 0, base + LRME_WR_IRQ_MASK0);
	writel(enable ? 0xfffff : 0, base + LRME_WR_IRQ_MASK1);
}

static int camss_lrme_reset(struct camss_lrme *lrme)
{
	reinit_completion(&lrme->reset_done);
	writel(1, lrme->base + LRME_TOP_RESET);

	return wait_for_completion_timeout(&lrme->reset_done,
					   msecs_to_jiffies(LRME_TIMEOUT_MS)) ? 0 : -ETIMEDOUT;
}

static int camss_lrme_runtime_resume(struct device *dev)
{
	struct camss_lrme *lrme = dev_get_drvdata(dev);
	int ret;

	ramoops_boot_progress("CAM lrme resume\n");
	ret = icc_set_bw(lrme->axi, LRME_AXI_BW_KBPS, LRME_AXI_BW_KBPS);
	ramoops_boot_progress("CAM lrme bandwidth %d\n", ret);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(lrme->clocks), lrme->clocks);
	ramoops_boot_progress("CAM lrme clocks %d\n", ret);
	if (ret)
		goto drop_bw;

	ret = reset_control_reset(lrme->reset);
	ramoops_boot_progress("CAM lrme block reset %d\n", ret);
	if (ret)
		goto disable_clocks;

	camss_lrme_ack(lrme);
	camss_lrme_irq_mask(lrme, true);
	enable_irq(lrme->irq);

	ret = camss_lrme_reset(lrme);
	ramoops_boot_progress("CAM lrme reset %d\n", ret);
	if (!ret)
		return 0;

	disable_irq(lrme->irq);
	camss_lrme_irq_mask(lrme, false);
disable_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(lrme->clocks), lrme->clocks);
drop_bw:
	icc_set_bw(lrme->axi, 0, 0);
	return ret;
}

static int camss_lrme_runtime_suspend(struct device *dev)
{
	struct camss_lrme *lrme = dev_get_drvdata(dev);

	disable_irq(lrme->irq);
	camss_lrme_irq_mask(lrme, false);
	clk_bulk_disable_unprepare(ARRAY_SIZE(lrme->clocks), lrme->clocks);
	icc_set_bw(lrme->axi, 0, 0);

	return 0;
}

static int camss_lrme_suspend(struct device *dev)
{
	if (!pm_runtime_status_suspended(dev))
		return -EBUSY;

	return pm_runtime_force_suspend(dev);
}

int camss_lrme_power_get(struct camss_lrme *lrme)
{
	return pm_runtime_resume_and_get(lrme->dev);
}

void camss_lrme_power_put(struct camss_lrme *lrme)
{
	pm_runtime_put_sync_suspend(lrme->dev);
}

int camss_lrme_read_versions(struct camss_lrme *lrme, u32 versions[CAMSS_LRME_VERSIONS])
{
	static const u16 offsets[] = {
		LRME_CLC_VERSION, LRME_RD_VERSION, LRME_WR_VERSION,
		LRME_TOP_VERSION, LRME_TITAN_VERSION,
	};
	unsigned int i;
	int ret;

	scoped_guard(mutex, &lrme->lock) {
		if (lrme->versions_valid) {
			memcpy(versions, lrme->versions, sizeof(lrme->versions));
			return 0;
		}
	}

	ret = camss_lrme_power_get(lrme);
	if (ret)
		return ret;

	scoped_guard(mutex, &lrme->lock) {
		if (!lrme->versions_valid) {
			for (i = 0; i < ARRAY_SIZE(offsets); i++)
				lrme->versions[i] = readl_relaxed(lrme->base + offsets[i]);
			lrme->versions_valid = true;
		}
		memcpy(versions, lrme->versions, sizeof(lrme->versions));
	}

	camss_lrme_power_put(lrme);
	return 0;
}

static void camss_lrme_read_port(void __iomem *base, const struct camss_lrme_port *port)
{
	writel_relaxed(!!port->stride, base + LRME_RD_CFG);
	if (!port->stride)
		return;

	writel_relaxed(port->address, base + LRME_RD_ADDRESS);
	writel_relaxed((u32)port->height << 16 | port->width, base + LRME_RD_SIZE);
	writel_relaxed(port->stride, base + LRME_RD_STRIDE);
	writel_relaxed(port->unpack, base + LRME_RD_UNPACK);
}

static void camss_lrme_write_port(void __iomem *base, const struct camss_lrme_port *port,
				  u32 pack)
{
	writel_relaxed(!!port->stride, base + LRME_WR_CFG);
	if (!port->stride)
		return;

	writel_relaxed(port->address, base + LRME_WR_ADDRESS);
	writel_relaxed(port->width, base + LRME_WR_WIDTH);
	writel_relaxed(port->height, base + LRME_WR_HEIGHT);
	writel_relaxed(pack, base + LRME_WR_PACK);
	writel_relaxed(port->stride, base + LRME_WR_STRIDE);
}

static bool camss_lrme_frame_done(struct camss_lrme *lrme)
{
	u32 events = atomic_read(&lrme->events);

	return events & LRME_TOP_ERROR || (events & LRME_FRAME_DONE) == LRME_FRAME_DONE;
}

int camss_lrme_run(struct camss_lrme *lrme, const struct camss_lrme_frame *frame,
		  const bool *cancelled)
{
	const struct camss_lrme_port *ports = frame->ports;
	void __iomem *base = lrme->base;
	unsigned int i;
	u32 outputs = 0;
	int ret;

	guard(mutex)(&lrme->lock);
	if (READ_ONCE(*cancelled))
		return -ECANCELED;

	atomic_set(&lrme->events, 0);

	camss_lrme_read_port(base + LRME_RD_CLIENT(0), &ports[CAMSS_LRME_TARGET]);
	camss_lrme_read_port(base + LRME_RD_CLIENT(1), &ports[CAMSS_LRME_REFERENCE]);
	camss_lrme_write_port(base + LRME_WR_CLIENT(0), &ports[CAMSS_LRME_DS2], 1);
	camss_lrme_write_port(base + LRME_WR_CLIENT(1), &ports[CAMSS_LRME_RESULT], 5);
	if (ports[CAMSS_LRME_DS2].stride)
		outputs |= BIT(0);
	if (ports[CAMSS_LRME_RESULT].stride)
		outputs |= BIT(1);
	writel_relaxed(outputs, base + LRME_WR_COMPOSITE_MASK);
	for (i = 0; i < frame->num_regs; i++)
		writel_relaxed(frame->regs[i].value, base + frame->regs[i].offset);

	writel(1, base + LRME_RD_GO);

	ret = wait_event_timeout(lrme->wait,
				 READ_ONCE(*cancelled) || camss_lrme_frame_done(lrme),
				 msecs_to_jiffies(LRME_TIMEOUT_MS));
	if (READ_ONCE(*cancelled))
		ret = -ECANCELED;
	else if (!ret)
		ret = -ETIMEDOUT;
	else if (atomic_read(&lrme->events) & LRME_TOP_ERROR)
		ret = -EIO;
	else
		return 0;

	/* Stop DMA before the caller releases the frame mappings. */
	if (camss_lrme_reset(lrme)) {
		disable_irq(lrme->irq);
		reset_control_reset(lrme->reset);
		camss_lrme_ack(lrme);
		camss_lrme_irq_mask(lrme, true);
		enable_irq(lrme->irq);
	}

	return ret;
}

void camss_lrme_wake(struct camss_lrme *lrme)
{
	wake_up(&lrme->wait);
}

static int camss_lrme_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camss_lrme *lrme;
	int ret;

	lrme = devm_kzalloc(dev, sizeof(*lrme), GFP_KERNEL);
	if (!lrme)
		return -ENOMEM;

	lrme->dev = dev;
	lrme->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lrme->base))
		return PTR_ERR(lrme->base);

	lrme->irq = platform_get_irq(pdev, 0);
	if (lrme->irq < 0)
		return lrme->irq;

	/* Power the camera fabric before the local branches. */
	lrme->clocks[0].id = "gcc-ahb";
	lrme->clocks[1].id = "gcc-axi";
	lrme->clocks[2].id = "cpas-ahb";
	lrme->clocks[3].id = "camnoc-axi";
	lrme->clocks[4].id = "lrme";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(lrme->clocks), lrme->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get LRME clocks\n");

	lrme->axi = devm_of_icc_get(dev, "axi");
	if (IS_ERR(lrme->axi))
		return dev_err_probe(dev, PTR_ERR(lrme->axi), "Cannot get LRME AXI path\n");

	lrme->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(lrme->reset))
		return dev_err_probe(dev, PTR_ERR(lrme->reset), "Cannot get LRME reset\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "Cannot set LRME DMA mask\n");

	ret = devm_mutex_init(dev, &lrme->lock);
	if (ret)
		return ret;
	init_completion(&lrme->reset_done);
	init_waitqueue_head(&lrme->wait);
	platform_set_drvdata(pdev, lrme);

	ret = devm_request_irq(dev, lrme->irq, camss_lrme_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), lrme);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot request LRME IRQ\n");

	return devm_pm_runtime_enable(dev);
}

static const struct dev_pm_ops camss_lrme_pm_ops = {
	RUNTIME_PM_OPS(camss_lrme_runtime_suspend, camss_lrme_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(camss_lrme_suspend, pm_runtime_force_resume)
};

static const struct of_device_id camss_lrme_of_match[] = {
	{ .compatible = "qcom,sm8150-cam-lrme" },
	{ .compatible = "" }
};

static struct platform_driver camss_lrme_driver = {
	.probe = camss_lrme_probe,
	.driver = {
		.name = "qcom-sm8150-lrme",
		.of_match_table = camss_lrme_of_match,
		.pm = pm_ptr(&camss_lrme_pm_ops),
	},
};
builtin_platform_driver(camss_lrme_driver);
