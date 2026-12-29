/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_ZSWAPD_H
#define _LINUX_ZSWAPD_H

#include <linux/types.h>

void wakeup_kshrink_slabd_all(int priority);

#ifdef CONFIG_SWAP
void wake_all_zswapd(void);
void zswapd_schedule_frozen_work(void);
bool current_is_zswapd(void);
unsigned long zswapd_reclaim_anon(unsigned long nr_to_reclaim);
#else
static inline void wake_all_zswapd(void)
{
}

static inline void zswapd_schedule_frozen_work(void)
{
}

static inline bool current_is_zswapd(void)
{
	return false;
}

static inline unsigned long zswapd_reclaim_anon(unsigned long nr_to_reclaim)
{
	return 0;
}
#endif /* CONFIG_SWAP */

#if defined(CONFIG_CGROUPS) && defined(CONFIG_SWAP)
bool cgroup_freezer_reclaim_ready(void);
bool cgroup_freezer_reclaim_has_pending(void);
unsigned long cgroup_freezer_reclaim_chunk(unsigned long max_pages,
					   bool (*should_abort)(void *priv),
					   void *priv);
#else
static inline bool cgroup_freezer_reclaim_ready(void)
{
	return false;
}

static inline bool cgroup_freezer_reclaim_has_pending(void)
{
	return false;
}

static inline unsigned long
cgroup_freezer_reclaim_chunk(unsigned long max_pages,
			     bool (*should_abort)(void *priv), void *priv)
{
	return 0;
}
#endif /* CONFIG_CGROUPS && CONFIG_SWAP */

#endif /* _LINUX_ZSWAPD_H */
