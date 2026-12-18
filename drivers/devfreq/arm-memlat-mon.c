// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/interconnect.h>
#include <linux/kernel_stat.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/perf/arm_pmuv3.h>
#include <linux/perf_event.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <soc/qcom/osm-l3.h>

#include "governor_memlat.h"

#define L2D_REFILL		0x17
#define L3D_REFILL		0x2a
#define LLCC_MISSES		0x1000

#define MEMLAT_EV_CYCLES	BIT(0)
#define MEMLAT_EV_INST		BIT(1)
#define MEMLAT_EV_MISS(slot)	BIT(2 + (slot))
#define MEMLAT_CACHE_US		4000
#define MEMLAT_MIN_ACTIVE_US	1000

enum memlat_miss_slot {
	MEMLAT_SLOT_L2D,
	MEMLAT_SLOT_L3D,
	MEMLAT_SLOT_LLCC,
	MEMLAT_SLOT_COUNT,
};

struct memlat_core_snap {
	u64 cycles;
	u64 instructions;
	u64 misses[MEMLAT_SLOT_COUNT];
	s64 usec;
	u64 idle_usec;
	u8 valid_mask;
};

struct memlat_core {
	/* Serializes PMU snapshot refreshes on this CPU. */
	struct mutex read_lock;
	struct perf_event *cycles;
	struct perf_event *instructions;
	struct perf_event *misses[MEMLAT_SLOT_COUNT];
	struct memlat_core_snap snap;
	unsigned int users;
	unsigned int latency_users;
	unsigned int miss_users[MEMLAT_SLOT_COUNT];
};

struct memlat_cpu {
	struct memlat_core *core;
	struct memlat_sample prev;
	u64 prev_idle_usec;
	bool was_idle;
};

struct arm_memlat {
	struct memlat_monitor mon;
	struct memlat_cpu *cpu;
	struct devfreq_dev_profile profile;
	struct device *dev;
	struct devfreq *df;
	struct icc_path *path;
	struct hlist_node node;
	u32 miss_type;
	u32 miss_event;
	u32 peak;
	u8 miss_slot;
	u8 ev_mask;
};

static DEFINE_PER_CPU(struct memlat_core, memlat_cores);
static int memlat_hp_state;

static struct perf_event *memlat_counter(int cpu, u32 type, u32 event)
{
	struct perf_event_attr attr = {
		.size = sizeof(attr),
		.type = type,
		.config = event,
		.pinned = 1,
	};

	return perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
}

/* Hotplug serializes counter ownership for the monitors on each CPU. */
static int memlat_online(unsigned int cpu, struct hlist_node *node)
{
	struct arm_memlat *lat = hlist_entry(node, struct arm_memlat, node);
	struct memlat_core *core = per_cpu_ptr(&memlat_cores, cpu);
	struct perf_event *cycles = NULL, *instructions = NULL, *misses = NULL;
	struct perf_event *event;
	u8 slot = lat->miss_slot;
	int ret;

	if (!cpumask_test_cpu(cpu, &lat->mon.cpus))
		return 0;

	if (!core->users) {
		event = memlat_counter(cpu, PERF_TYPE_RAW, ARMV8_PMUV3_PERFCTR_CPU_CYCLES);
		if (IS_ERR(event))
			goto fail;
		cycles = event;
	}

	if (!lat->mon.compute) {
		if (!core->latency_users) {
			event = memlat_counter(cpu, PERF_TYPE_RAW,
					       ARMV8_PMUV3_PERFCTR_INST_RETIRED);
			if (IS_ERR(event))
				goto put_cycles;
			instructions = event;
		}

		if (!core->miss_users[slot]) {
			event = memlat_counter(cpu, lat->miss_type, lat->miss_event);
			if (IS_ERR(event))
				goto put_inst;
			misses = event;
		}
	}

	scoped_guard(mutex, &core->read_lock) {
		if (cycles)
			core->cycles = cycles;
		if (!lat->mon.compute) {
			if (instructions)
				core->instructions = instructions;
			if (misses)
				core->misses[slot] = misses;
			core->miss_users[slot]++;
			core->latency_users++;
		}
		core->users++;
		core->snap.valid_mask = 0;
	}
	lat->cpu[cpu].core = core;
	lat->cpu[cpu].prev.usec = 0;
	lat->cpu[cpu].was_idle = false;
	return 0;

put_inst:
	if (instructions)
		perf_event_release_kernel(instructions);
put_cycles:
	if (cycles)
		perf_event_release_kernel(cycles);
fail:
	ret = PTR_ERR(event);
	/* A failed monitor may defer probe but must never block CPU bringup. */
	if (hlist_unhashed(node))
		return ret == -ENOENT || ret == -ENODEV ? -EPROBE_DEFER : ret;

	dev_warn_ratelimited(lat->dev, "CPU%u counters unavailable: %d\n", cpu, ret);
	return 0;
}

static int memlat_offline(unsigned int cpu, struct hlist_node *node)
{
	struct arm_memlat *lat = hlist_entry(node, struct arm_memlat, node);
	struct memlat_cpu *c = &lat->cpu[cpu];
	struct memlat_core *core = c->core;
	struct perf_event *cycles = NULL, *instructions = NULL, *misses = NULL;

	if (!core)
		return 0;

	scoped_guard(mutex, &core->read_lock) {
		if (!lat->mon.compute) {
			u8 slot = lat->miss_slot;

			if (!--core->miss_users[slot]) {
				misses = core->misses[slot];
				core->misses[slot] = NULL;
			}
			if (!--core->latency_users) {
				instructions = core->instructions;
				core->instructions = NULL;
			}
		}
		c->core = NULL;
		c->prev.usec = 0;
		c->was_idle = false;
		if (!--core->users) {
			cycles = core->cycles;
			core->cycles = NULL;
		}
		core->snap.valid_mask = 0;
	}

	if (misses)
		perf_event_release_kernel(misses);
	if (instructions)
		perf_event_release_kernel(instructions);
	if (cycles)
		perf_event_release_kernel(cycles);
	return 0;
}

static void memlat_read_core(void *arg)
{
	struct memlat_core *core = arg;
	struct memlat_core_snap snap = {};
	int cpu = smp_processor_id();
	unsigned int i;

	if (core->cycles &&
	    !perf_event_read_local(core->cycles, &snap.cycles, NULL, NULL))
		snap.valid_mask |= MEMLAT_EV_CYCLES;
	if (core->instructions &&
	    !perf_event_read_local(core->instructions, &snap.instructions, NULL, NULL))
		snap.valid_mask |= MEMLAT_EV_INST;
	for (i = 0; i < MEMLAT_SLOT_COUNT; i++) {
		if (core->misses[i] &&
		    !perf_event_read_local(core->misses[i], &snap.misses[i], NULL, NULL))
			snap.valid_mask |= MEMLAT_EV_MISS(i);
	}
	snap.usec = ktime_to_us(ktime_get());
	snap.idle_usec = get_cpu_idle_time_us(cpu, NULL) +
			 get_cpu_iowait_time_us(cpu, NULL);
	core->snap = snap;
}

static int memlat_get_snap(struct memlat_core *core, int cpu, u8 req_mask,
			   struct memlat_core_snap *out)
{
	s64 now_us = ktime_to_us(ktime_get());

	guard(mutex)(&core->read_lock);
	if ((core->snap.valid_mask & req_mask) != req_mask ||
	    now_us - core->snap.usec >= MEMLAT_CACHE_US) {
		if (cpu != raw_smp_processor_id() &&
		    idle_cpu(cpu) && !guacamole_interaction_active())
			return -EAGAIN;
		core->snap.valid_mask = 0;
		if (smp_call_function_single(cpu, memlat_read_core, core, true))
			return -ENODATA;
	}
	if ((core->snap.valid_mask & req_mask) != req_mask)
		return -ENODATA;

	*out = core->snap;
	return 0;
}

static void memlat_sample_cpu(struct memlat_monitor *mon, int cpu, struct memlat_sample *s)
{
	struct arm_memlat *lat = container_of(mon, struct arm_memlat, mon);
	struct memlat_cpu *c = &lat->cpu[cpu];
	struct memlat_core_snap snap;
	struct memlat_sample now = {};
	s64 delta_wall, max_delta_us;
	int ret;

	if (mon->reset) {
		c->prev.usec = 0;
		c->was_idle = false;
	}
	if (!c->core)
		return;
	if (idle_cpu(cpu)) {
		c->was_idle = true;
		return;
	}
	ret = memlat_get_snap(c->core, cpu, lat->ev_mask, &snap);
	if (ret == -EAGAIN) {
		c->was_idle = true;
		return;
	}
	if (ret) {
		c->prev.usec = 0;
		c->was_idle = false;
		return;
	}

	now.usec = snap.usec;
	now.cycles = snap.cycles;
	if (!lat->mon.compute) {
		now.instructions = snap.instructions;
		now.misses = snap.misses[lat->miss_slot];
	}

	if (!c->prev.usec || now.cycles < c->prev.cycles ||
	    (!lat->mon.compute &&
	     (now.instructions < c->prev.instructions || now.misses < c->prev.misses))) {
		c->prev = now;
		c->prev_idle_usec = snap.idle_usec;
		c->was_idle = false;
		return;
	}

	delta_wall = now.usec - c->prev.usec;
	if (delta_wall <= 0)
		return;

	max_delta_us = max_t(s64, 2LL * READ_ONCE(lat->profile.polling_ms) * USEC_PER_MSEC,
			     25000LL);
	if (c->was_idle || delta_wall > max_delta_us) {
		s64 active_usec = 0;

		if (snap.idle_usec >= c->prev_idle_usec)
			active_usec = delta_wall - (s64)(snap.idle_usec - c->prev_idle_usec);
		if (active_usec < MEMLAT_MIN_ACTIVE_US)
			goto out_update;
	}

	s->usec = delta_wall;
	s->cycles = now.cycles - c->prev.cycles;
	s->instructions = now.instructions - c->prev.instructions;
	s->misses = now.misses - c->prev.misses;

out_update:
	c->prev = now;
	c->prev_idle_usec = snap.idle_usec;
	c->was_idle = false;
}

static int memlat_set_freq(struct device *dev, unsigned long *freq, u32 flags)
{
	struct arm_memlat *lat = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	u32 peak;
	int ret;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	if (lat->profile.is_bandwidth)
		peak = Bps_to_icc((u64)*freq * SZ_1M);
	else
		peak = *freq / 1000 * 16;
	if (lat->mon.idle && (lat->mon.suspended || *freq == lat->mon.map[0].target))
		peak = 0;
	if (peak == lat->peak)
		return 0;

	ret = icc_set_bw(lat->path, 0, peak);
	if (!ret)
		lat->peak = peak;
	return ret;
}

static int memlat_miss_type(struct device *dev, u32 event)
{
	struct device_node *np __free(device_node) = NULL;
	struct platform_device *pdev;
	struct pmu *pmu;
	int type;

	if (event == L2D_REFILL || event == L3D_REFILL)
		return PERF_TYPE_RAW;
	if (event != LLCC_MISSES)
		return -EINVAL;

	np = of_get_parent(dev->of_node);
	if (!of_device_is_compatible(np, "qcom,sm8150-llcc-pmu"))
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -EPROBE_DEFER;

	/* The PMU owns and unregisters these devices before teardown. */
	pmu = platform_get_drvdata(pdev);
	type = pmu ? pmu->type : -EPROBE_DEFER;
	put_device(&pdev->dev);
	return type;
}

static int memlat_parse_map(struct arm_memlat *lat)
{
	struct devfreq_dev_profile *profile = &lat->profile;
	struct memlat_monitor *mon = &lat->mon;
	bool ddr = mon->compute || lat->miss_event == LLCC_MISSES;
	struct device *dev = lat->dev;
	const __be32 *data;
	u32 last_hz = 0;
	unsigned int i;
	int len, ret;

	ret = guacamole_sm8150_revision();
	if (ret < 0)
		return ret;
	data = of_get_property(dev->of_node, ret == 1 ? "qcom,core-dev-table-v1" :
			       "qcom,core-dev-table-v2", &len);
	if (!data || len <= 0 || len % sizeof(*mon->map))
		return -EINVAL;

	mon->count = len / sizeof(*mon->map);
	if (mon->count > 16)
		return -EINVAL;
	mon->map = devm_kcalloc(dev, mon->count, sizeof(*mon->map), GFP_KERNEL);
	if (!mon->map)
		return -ENOMEM;

	if (lat->miss_event == L2D_REFILL) {
		ret = qcom_osm_l3_get_freqs(dev, &profile->freq_table);
		if (ret < 0)
			return ret;
		profile->max_state = ret;
	} else {
		ret = guacamole_bw_table(dev, ddr, profile);
		if (ret)
			return ret;
	}

	for (i = 0; i < profile->max_state; i++) {
		if (!profile->freq_table[i] ||
		    (i && profile->freq_table[i] <= profile->freq_table[i - 1]))
			return -EINVAL;
		ret = dev_pm_opp_add(dev, profile->freq_table[i], 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < mon->count; i++) {
		struct memlat_entry *entry = &mon->map[i];
		u32 hz;

		entry->cpu_khz = be32_to_cpup(data++);
		hz = be32_to_cpup(data++);
		if (entry->cpu_khz < 1000 || (i && entry->cpu_khz <= entry[-1].cpu_khz) ||
		    !hz || hz % 1000 || hz < last_hz)
			return -EINVAL;
		last_hz = hz;

		if (profile->is_bandwidth) {
			/* DDR transfers four bytes per cycle, LLCC transfers 16. */
			entry->target = (u64)hz * (ddr ? 4 : 16) / SZ_1M;
			if (!entry->target)
				return -EINVAL;
			continue;
		}

		entry->target = hz;
	}
	return 0;
}

static void memlat_release(void *data)
{
	struct arm_memlat *lat = data;

	if (!hlist_unhashed(&lat->node))
		cpuhp_state_remove_instance(memlat_hp_state, &lat->node);
	dev_pm_opp_remove_all_dynamic(lat->dev);
}

static int memlat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct arm_memlat *lat;
	struct devfreq *df;
	int count, i, ret;

	lat = devm_kzalloc(dev, sizeof(*lat), GFP_KERNEL);
	if (!lat)
		return -ENOMEM;

	lat->dev = dev;
	platform_set_drvdata(pdev, lat);
	count = of_count_phandle_with_args(dev->of_node, "qcom,cpulist", NULL);
	if (count <= 0 || count > 4 || count > nr_cpu_ids)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		struct device_node *np __free(device_node) =
			of_parse_phandle(dev->of_node, "qcom,cpulist", i);
		int cpu = np ? of_cpu_node_to_id(np) : -EINVAL;

		if (cpu < 0 || cpumask_test_and_set_cpu(cpu, &lat->mon.cpus))
			return -EINVAL;
	}
	lat->cpu = devm_kcalloc(dev, nr_cpu_ids, sizeof(*lat->cpu), GFP_KERNEL);
	if (!lat->cpu)
		return -ENOMEM;

	lat->mon.compute = of_device_is_compatible(dev->of_node, "qcom,sm8150-cpu-mon");
	lat->ev_mask = MEMLAT_EV_CYCLES;
	if (!lat->mon.compute) {
		ret = of_property_read_u32(dev->of_node, "qcom,cachemiss-ev", &lat->miss_event);
		if (ret)
			return ret;
		switch (lat->miss_event) {
		case L2D_REFILL:
			lat->miss_slot = MEMLAT_SLOT_L2D;
			break;
		case L3D_REFILL:
			lat->miss_slot = MEMLAT_SLOT_L3D;
			break;
		case LLCC_MISSES:
			lat->miss_slot = MEMLAT_SLOT_LLCC;
			break;
		default:
			return -EINVAL;
		}
		ret = memlat_miss_type(dev, lat->miss_event);
		if (ret < 0)
			return dev_err_probe(dev, ret, "cannot find miss counter\n");
		lat->miss_type = ret;
		lat->ev_mask |= MEMLAT_EV_INST | MEMLAT_EV_MISS(lat->miss_slot);
	}

	lat->path = devm_of_icc_get(dev, NULL);
	if (IS_ERR_OR_NULL(lat->path))
		return dev_err_probe(dev, lat->path ? PTR_ERR(lat->path) : -EINVAL,
				     "cannot get memory path\n");

	ret = devm_add_action_or_reset(dev, memlat_release, lat);
	if (ret)
		return ret;
	ret = memlat_parse_map(lat);
	if (ret)
		return dev_err_probe(dev, ret, "cannot load frequency map\n");
	ret = cpuhp_state_add_instance(memlat_hp_state, &lat->node);
	if (ret)
		return dev_err_probe(dev, ret, "cannot start PMU counters\n");

	INIT_LIST_HEAD(&lat->mon.node);
	lat->mon.ratio_ceil = 10;
	lat->mon.sample = memlat_sample_cpu;
	lat->profile.polling_ms = 50;
	lat->profile.target = memlat_set_freq;
	lat->profile.dev_groups = lat->mon.compute ? compute_groups : memlat_groups;
	df = devm_devfreq_add_device(dev, &lat->profile,
				     lat->mon.compute ? COMPUTE_GOVERNOR : MEMLAT_GOVERNOR,
				     &lat->mon);
	if (IS_ERR(df))
		return dev_err_probe(dev, PTR_ERR(df), "cannot register devfreq\n");

	lat->df = df;
	return devm_devfreq_register_opp_notifier(dev, df);
}

static const struct of_device_id memlat_match[] = {
	{ .compatible = "qcom,sm8150-memlat" },
	{ .compatible = "qcom,sm8150-cpu-mon" },
	{ }
};

static int memlat_suspend(struct device *dev)
{
	struct arm_memlat *lat = dev_get_drvdata(dev);

	return devfreq_suspend_device(lat->df);
}

static int memlat_resume(struct device *dev)
{
	struct arm_memlat *lat = dev_get_drvdata(dev);

	return devfreq_resume_device(lat->df);
}

static DEFINE_SIMPLE_DEV_PM_OPS(memlat_pm_ops, memlat_suspend, memlat_resume);

static struct platform_driver memlat_driver = {
	.probe = memlat_probe,
	.driver = {
		.name = "arm-memlat-mon",
		.of_match_table = memlat_match,
		.pm = pm_sleep_ptr(&memlat_pm_ops),
	},
};

static int __init arm_memlat_init(void)
{
	int cpu, ret;

	for_each_possible_cpu(cpu)
		mutex_init(&per_cpu(memlat_cores, cpu).read_lock);

	ret = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN, "devfreq/memlat:online",
				      memlat_online, memlat_offline);
	if (ret < 0)
		return ret;
	memlat_hp_state = ret;
	ret = platform_driver_register(&memlat_driver);
	if (ret)
		cpuhp_remove_multi_state(memlat_hp_state);
	return ret;
}
late_initcall(arm_memlat_init);
