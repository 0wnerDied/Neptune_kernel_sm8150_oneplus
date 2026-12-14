/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NET_CNSS_PREALLOC_H
#define _NET_CNSS_PREALLOC_H

#include <linux/sizes.h>
#include <linux/types.h>

#define WCNSS_PRE_ALLOC_GET_THRESHOLD SZ_4K

void *wcnss_prealloc_get(size_t size);
bool wcnss_prealloc_put(void *ptr);

#endif
