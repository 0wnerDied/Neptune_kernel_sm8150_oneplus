/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ICNSS_DUMP_H_
#define _ICNSS_DUMP_H_

#include <linux/types.h>

struct device;
struct icnss_dump;

struct icnss_dump *icnss_dump_register(struct device *parent);
void icnss_dump_unregister(struct icnss_dump *dump);
bool icnss_dump_requested(struct icnss_dump *dump);
int icnss_dump_submit(struct icnss_dump *dump, void *snapshot, size_t len);

#endif /* _ICNSS_DUMP_H_ */
