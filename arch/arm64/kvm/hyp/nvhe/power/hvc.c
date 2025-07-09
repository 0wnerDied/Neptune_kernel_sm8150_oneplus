// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2023 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */

#include <nvhe/pkvm.h>

struct hvc_power_domain {
	struct kvm_power_domain			*pd;
	const struct kvm_power_domain_ops	*ops;
};

/*
 * Written once per domain at driver init, read by host HVCs on any CPU: @ops
 * is published last, with release semantics.
 */
static struct hvc_power_domain handlers[MAX_POWER_DOMAINS];

int pkvm_init_hvc_pd(struct kvm_power_domain *pd,
		     const struct kvm_power_domain_ops *ops)
{
	struct hvc_power_domain *handler;

	if (pd->device_id >= MAX_POWER_DOMAINS)
		return -E2BIG;

	if (!ops || !ops->power_on || !ops->power_off)
		return -EINVAL;

	handler = &handlers[pd->device_id];
	if (handler->ops)
		return -EBUSY;

	handler->pd = pd;
	/* Publish after @pd, paired with pkvm_host_hvc_pd() */
	smp_store_release(&handler->ops, ops);

	return 0;
}

int pkvm_host_hvc_pd(u64 device_id, u64 on)
{
	const struct kvm_power_domain_ops *ops;
	struct hvc_power_domain *handler;

	if (device_id >= MAX_POWER_DOMAINS)
		return -E2BIG;

	device_id = array_index_nospec(device_id, MAX_POWER_DOMAINS);
	handler = &handlers[device_id];

	/* Paired with the release in pkvm_init_hvc_pd(), @pd is valid after it */
	ops = smp_load_acquire(&handler->ops);
	if (!ops)
		return -ENOENT;

	if (on)
		return ops->power_on(handler->pd);

	return ops->power_off(handler->pd);
}
