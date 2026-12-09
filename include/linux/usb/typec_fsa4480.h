/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_USB_TYPEC_FSA4480_H
#define __LINUX_USB_TYPEC_FSA4480_H

#include <linux/errno.h>
#include <linux/notifier.h>

struct device_node;

enum fsa4480_audio_event {
	FSA4480_AUDIO_DETACH = 0,
	FSA4480_AUDIO_ATTACH = 1,
};

#if IS_REACHABLE(CONFIG_TYPEC_MUX_FSA4480)
int fsa4480_register_audio_notifier(struct device_node *np,
				    struct notifier_block *nb);
int fsa4480_unregister_audio_notifier(struct device_node *np,
				      struct notifier_block *nb);
int fsa4480_swap_gnd_mic(struct device_node *np);
#else
static inline int fsa4480_register_audio_notifier(struct device_node *np,
						  struct notifier_block *nb)
{
	return -EOPNOTSUPP;
}

static inline int fsa4480_unregister_audio_notifier(struct device_node *np,
						    struct notifier_block *nb)
{
	return -EOPNOTSUPP;
}

static inline int fsa4480_swap_gnd_mic(struct device_node *np)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* __LINUX_USB_TYPEC_FSA4480_H */
