// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem_state.h>

struct smp2p_sleepstate {
	struct qcom_smem_state *state;
	u32 awake_mask;
};

static int smp2p_sleepstate_suspend(struct device *dev)
{
	struct smp2p_sleepstate *sleepstate = dev_get_drvdata(dev);

	return qcom_smem_state_update_bits(sleepstate->state,
					  sleepstate->awake_mask, 0);
}

static int smp2p_sleepstate_resume(struct device *dev)
{
	struct smp2p_sleepstate *sleepstate = dev_get_drvdata(dev);

	return qcom_smem_state_update_bits(sleepstate->state,
					  sleepstate->awake_mask,
					  sleepstate->awake_mask);
}

static const struct dev_pm_ops smp2p_sleepstate_pm_ops = {
	.suspend = smp2p_sleepstate_suspend,
	.resume = smp2p_sleepstate_resume,
};

static irqreturn_t smp2p_sleepstate_irq(int irq, void *data)
{
	__pm_wakeup_event(data, 200);
	return IRQ_HANDLED;
}

static void smp2p_sleepstate_unregister_wakeup(void *data)
{
	wakeup_source_unregister(data);
}

static int smp2p_sleepstate_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct smp2p_sleepstate *sleepstate;
	struct wakeup_source *wakeup;
	unsigned int bit;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	sleepstate = devm_kzalloc(dev, sizeof(*sleepstate), GFP_KERNEL);
	if (!sleepstate)
		return -ENOMEM;

	sleepstate->state = devm_qcom_smem_state_get(dev, NULL, &bit);
	if (IS_ERR(sleepstate->state))
		return dev_err_probe(dev, PTR_ERR(sleepstate->state),
				     "failed to get awake state\n");

	if (bit >= BITS_PER_TYPE(u32))
		return dev_err_probe(dev, -EINVAL, "invalid awake bit %u\n", bit);

	sleepstate->awake_mask = BIT_U32(bit);

	wakeup = wakeup_source_register(dev, dev_name(dev));
	if (!wakeup)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, smp2p_sleepstate_unregister_wakeup,
				       wakeup);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, smp2p_sleepstate_irq, 0,
				       dev_name(dev), wakeup);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request wake IRQ\n");

	platform_set_drvdata(pdev, sleepstate);
	ret = smp2p_sleepstate_resume(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to publish awake state\n");

	return 0;
}

static const struct of_device_id smp2p_sleepstate_of_match[] = {
	{ .compatible = "qcom,sm8150-smp2p-sleepstate" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, smp2p_sleepstate_of_match);

static struct platform_driver smp2p_sleepstate_driver = {
	.probe = smp2p_sleepstate_probe,
	.driver = {
		.name = "qcom-smp2p-sleepstate",
		.of_match_table = smp2p_sleepstate_of_match,
		.pm = &smp2p_sleepstate_pm_ops,
	},
};
module_platform_driver(smp2p_sleepstate_driver);

MODULE_DESCRIPTION("Qualcomm SMP2P sleep state exchange");
MODULE_LICENSE("GPL");
