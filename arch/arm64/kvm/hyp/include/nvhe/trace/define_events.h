/* SPDX-License-Identifier: GPL-2.0 */

#undef HYP_EVENT
#define HYP_EVENT(__name, __proto, __struct, __assign, __printk)	\
	struct hyp_event_id hyp_event_id_##__name			\
	__section(".hyp.event_ids."#__name) = {				\
		.enabled = ATOMIC_INIT(0),				\
	}

#define HYP_EVENT_MULTI_READ
#ifndef HYP_EVENT_FILE
#define HYP_EVENT_FILE <asm/kvm_hypevents.h>
#endif
#include HYP_EVENT_FILE
#undef HYP_EVENT_MULTI_READ
