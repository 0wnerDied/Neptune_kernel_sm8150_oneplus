// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM8150 DDR latency aggregator
 * Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/perf_event.h>
#include <linux/platform_device.h>

#include <asm/cputype.h>
#include <asm/smp_plat.h>

#define LAGG_CFG		0x200
#define LAGG_ENABLE		BIT(0)
#define LAGG_CLEAR		BIT(4)
#define LAGG_COUNT(cpu)		(0x220 + 4 * (cpu))
#define LAGG_COUNT_MASK		GENMASK(23, 0)
#define LAGG_COUNTERS		8
#define LLCC_MISSES		0x1000

struct llcc_pmu {
	struct pmu pmu;
	void __iomem *base;
	raw_spinlock_t lock;
	unsigned int users;
	u64 total[LAGG_COUNTERS];
	ktime_t last_read;
};

static int llcc_event_init(struct perf_event *event)
{
	unsigned int index;

	if (event->attr.type != event->pmu->type)
		return -ENOENT;
	if (event->attr.config != LLCC_MISSES || event->cpu < 0 ||
	    event->cpu >= nr_cpu_ids || !cpu_possible(event->cpu) ||
	    event->attach_state & PERF_ATTACH_TASK)
		return -EINVAL;
	if (is_sampling_event(event) || has_branch_stack(event))
		return -EOPNOTSUPP;

	index = MPIDR_AFFINITY_LEVEL(cpu_logical_map(event->cpu), 1);
	if (index >= LAGG_COUNTERS)
		return -EINVAL;
	event->hw.idx = index;
	return 0;
}

/* Clearing LAGG resets all eight counters together. */
static void llcc_snapshot(struct llcc_pmu *llcc)
{
	unsigned int i;
	u32 count;

	writel_relaxed(0, llcc->base + LAGG_CFG);
	for (i = 0; i < LAGG_COUNTERS; i++) {
		count = readl_relaxed(llcc->base + LAGG_COUNT(i));
		llcc->total[i] += (count & LAGG_COUNT_MASK) * 8;
	}
	writel_relaxed(LAGG_CLEAR, llcc->base + LAGG_CFG);
	if (llcc->users)
		writel_relaxed(LAGG_ENABLE, llcc->base + LAGG_CFG);
	llcc->last_read = ktime_get();
}

static void llcc_event_update(struct perf_event *event, struct llcc_pmu *llcc)
{
	u64 total = llcc->total[event->hw.idx];

	local64_add(total - local64_read(&event->hw.prev_count), &event->count);
	local64_set(&event->hw.prev_count, total);
}

static void llcc_event_read(struct perf_event *event)
{
	struct llcc_pmu *llcc = container_of(event->pmu, struct llcc_pmu, pmu);

	guard(raw_spinlock_irqsave)(&llcc->lock);
	if (event->hw.state & PERF_HES_STOPPED)
		return;
	if (ktime_ms_delta(ktime_get(), llcc->last_read) > 1)
		llcc_snapshot(llcc);
	llcc_event_update(event, llcc);
}

static void llcc_event_start(struct perf_event *event, int flags)
{
	struct llcc_pmu *llcc = container_of(event->pmu, struct llcc_pmu, pmu);

	guard(raw_spinlock_irqsave)(&llcc->lock);
	if (!(event->hw.state & PERF_HES_STOPPED))
		return;
	if (llcc->users++) {
		llcc_snapshot(llcc);
	} else {
		writel_relaxed(LAGG_CLEAR, llcc->base + LAGG_CFG);
		writel_relaxed(LAGG_ENABLE, llcc->base + LAGG_CFG);
		llcc->last_read = ktime_get();
	}
	local64_set(&event->hw.prev_count, llcc->total[event->hw.idx]);
	event->hw.state = 0;
}

static void llcc_event_stop(struct perf_event *event, int flags)
{
	struct llcc_pmu *llcc = container_of(event->pmu, struct llcc_pmu, pmu);

	guard(raw_spinlock_irqsave)(&llcc->lock);
	if (event->hw.state & PERF_HES_STOPPED)
		return;
	llcc->users--;
	llcc_snapshot(llcc);
	llcc_event_update(event, llcc);
	event->hw.state = PERF_HES_STOPPED | PERF_HES_UPTODATE;
}

static int llcc_event_add(struct perf_event *event, int flags)
{
	event->hw.state = PERF_HES_STOPPED | PERF_HES_UPTODATE;
	if (flags & PERF_EF_START)
		llcc_event_start(event, flags);
	return 0;
}

static void llcc_pmu_unregister(void *data)
{
	perf_pmu_unregister(data);
}

static void llcc_remove_monitor(void *data)
{
	of_platform_device_destroy(data, NULL);
}

static int llcc_create_monitors(struct device *dev)
{
	for_each_available_child_of_node_scoped(dev->of_node, np) {
		char *name __free(kfree) = NULL;
		struct platform_device *pdev;
		int ret;

		if (!of_device_is_compatible(np, "qcom,sm8150-memlat") &&
		    !of_device_is_compatible(np, "qcom,sm8150-cpu-mon"))
			continue;

		/* The Android power scripts address each target under /soc. */
		name = kasprintf(GFP_KERNEL, "%s:%pOFn", dev_name(dev->parent), np);
		if (!name)
			return -ENOMEM;
		pdev = of_platform_device_create(np, name, dev->parent);
		if (!pdev)
			return -ENODEV;

		ret = devm_add_action_or_reset(dev, llcc_remove_monitor, &pdev->dev);
		if (ret)
			return ret;
	}

	return 0;
}

static int llcc_pmu_probe(struct platform_device *pdev)
{
	struct llcc_pmu *llcc;
	struct resource *res;
	int ret;

	llcc = devm_kzalloc(&pdev->dev, sizeof(*llcc), GFP_KERNEL);
	if (!llcc)
		return -ENOMEM;

	llcc->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(llcc->base))
		return PTR_ERR(llcc->base);
	if (resource_size(res) < LAGG_COUNT(LAGG_COUNTERS))
		return -EINVAL;

	raw_spin_lock_init(&llcc->lock);
	llcc->pmu = (struct pmu) {
		.parent = &pdev->dev,
		.task_ctx_nr = perf_invalid_context,
		.capabilities = PERF_PMU_CAP_NO_EXCLUDE,
		.event_init = llcc_event_init,
		.add = llcc_event_add,
		.del = llcc_event_stop,
		.start = llcc_event_start,
		.stop = llcc_event_stop,
		.read = llcc_event_read,
	};

	ret = perf_pmu_register(&llcc->pmu, "llcc-pmu", -1);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "cannot register LLCC PMU\n");

	platform_set_drvdata(pdev, &llcc->pmu);
	ret = devm_add_action_or_reset(&pdev->dev, llcc_pmu_unregister, &llcc->pmu);
	if (ret || !IS_ENABLED(CONFIG_ARM_MEMLAT_MON))
		return ret;

	return llcc_create_monitors(&pdev->dev);
}

static const struct of_device_id llcc_pmu_match[] = {
	{ .compatible = "qcom,sm8150-llcc-pmu" },
	{ }
};

static struct platform_driver llcc_pmu_driver = {
	.probe = llcc_pmu_probe,
	.driver = {
		.name = "qcom-llcc-pmu",
		.of_match_table = llcc_pmu_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(llcc_pmu_driver);
