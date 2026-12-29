/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ZRAM_DEDUP_H_
#define _ZRAM_DEDUP_H_

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/list.h>
#include <linux/refcount.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct zram;

#define ZRAM_DEDUP_FLAG_HUGE	BIT(0)
#define ZRAM_DEDUP_LOCK_SHARDS	512U
#define ZRAM_DEDUP_MAX_CANDS	4U
#define ZRAM_DEDUP_MAX_ENTRIES	2097152UL

struct zram_dedup_entry {
	struct hlist_node node;
	unsigned long handle;
	refcount_t refcnt;
	u32 checksum;
	u16 len;
	u16 flags;
};

struct zram_dedup {
	struct hlist_head *buckets;
	unsigned long nr_buckets;
	unsigned long bucket_mask;
	unsigned long max_entries;
	/* Protects bucket chains for matching shard indices */
	spinlock_t locks[ZRAM_DEDUP_LOCK_SHARDS];
	atomic_t enabled;
	atomic64_t unique_entries;
	atomic64_t unique_bytes;
	atomic64_t total_slots;
	atomic64_t total_bytes;
	atomic64_t dedup_hits;
	atomic64_t hash_collisions;
	atomic64_t fallback_non_dedup;
};

#ifdef CONFIG_ZRAM_DEDUP
int zram_dedup_cache_init(void);
void zram_dedup_cache_destroy(void);
int zram_dedup_init(struct zram *zram, unsigned long num_pages);
void zram_dedup_destroy(struct zram *zram);

bool zram_dedup_enabled(struct zram *zram);
void zram_dedup_set_enabled(struct zram *zram, bool enable);

struct zram_dedup_entry *zram_dedup_find_and_get(struct zram *zram,
						 const void *buf,
						 unsigned int len,
						 u32 checksum, u16 flags);
struct zram_dedup_entry *zram_dedup_insert(struct zram *zram,
					   unsigned long handle,
					   u32 checksum, unsigned int len,
					   u16 flags);
void zram_dedup_slot_attach(struct zram *zram, struct zram_dedup_entry *entry,
			    bool is_hit);
void zram_dedup_slot_put(struct zram *zram, struct zram_dedup_entry *entry);
void zram_dedup_put_ref(struct zram *zram, struct zram_dedup_entry *entry);
bool zram_dedup_try_detach_single(struct zram *zram,
				  struct zram_dedup_entry *entry);
ssize_t zram_dedup_stat_show(struct zram *zram, char *buf);

static inline unsigned long
zram_dedup_entry_handle(const struct zram_dedup_entry *entry)
{
	return entry->handle;
}
#else
static inline int zram_dedup_cache_init(void)
{
	return 0;
}

static inline void zram_dedup_cache_destroy(void)
{
}

static inline int zram_dedup_init(struct zram *zram, unsigned long num_pages)
{
	return 0;
}

static inline void zram_dedup_destroy(struct zram *zram)
{
}

static inline bool zram_dedup_enabled(struct zram *zram)
{
	return false;
}

static inline struct zram_dedup_entry *
zram_dedup_find_and_get(struct zram *zram, const void *buf, unsigned int len,
			u32 checksum, u16 flags)
{
	return NULL;
}

static inline struct zram_dedup_entry *
zram_dedup_insert(struct zram *zram, unsigned long handle, u32 checksum,
		  unsigned int len, u16 flags)
{
	return NULL;
}

static inline void zram_dedup_slot_attach(struct zram *zram,
					  struct zram_dedup_entry *entry,
					  bool is_hit)
{
}

static inline void zram_dedup_slot_put(struct zram *zram,
				       struct zram_dedup_entry *entry)
{
}

static inline void zram_dedup_put_ref(struct zram *zram,
				      struct zram_dedup_entry *entry)
{
}

static inline bool
zram_dedup_try_detach_single(struct zram *zram,
			     struct zram_dedup_entry *entry)
{
	return false;
}
#endif

#endif /* _ZRAM_DEDUP_H_ */
