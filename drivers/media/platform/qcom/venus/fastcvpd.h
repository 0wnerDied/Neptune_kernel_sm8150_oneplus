/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2018, The Linux Foundation. All rights reserved. */
#ifndef __VENUS_FASTCVPD_H__
#define __VENUS_FASTCVPD_H__

#include <linux/types.h>

struct device;

struct fastcvpd_queue {
	void *kva;
	dma_addr_t iova;
	u32 size;
};

enum fastcvpd_state {
	FASTCVPD_OFF,
	FASTCVPD_RUNNING,
	FASTCVPD_SUSPENDED,
};

#ifdef CONFIG_MSM_FASTCVPD
struct fastcvpd_queue *fastcvpd_create(struct device *dev, u32 size);
int fastcvpd_set_state(struct fastcvpd_queue *queue, enum fastcvpd_state state);
#else
static inline struct fastcvpd_queue *fastcvpd_create(struct device *dev, u32 size)
{
	return NULL;
}

static inline int fastcvpd_set_state(struct fastcvpd_queue *queue, enum fastcvpd_state state)
{
	return 0;
}
#endif
#endif
