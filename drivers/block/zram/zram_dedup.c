// SPDX-License-Identifier: GPL-2.0-only
/*
 * Inline lock-sharded hardware-CRC32C deduplication for zram.
 */

#include <linux/highmem.h>
#include <linux/log2.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include "zram_dedup.h"
#include "zram_drv.h"

static struct kmem_cache *zram_dedup_cache;

static inline unsigned long zram_dedup_bucket(const struct zram_dedup *dedup,
					      u32 checksum)
{
	return checksum & dedup->bucket_mask;
}

static inline unsigned int zram_dedup_shard(unsigned long bucket)
{
	return bucket & (ZRAM_DEDUP_LOCK_SHARDS - 1);
}

static bool zram_dedup_match_obj(struct zs_pool *pool, unsigned long handle,
				 const void *buf, unsigned int len)
{
	struct scatterlist sg[2];
	struct scatterlist *s;
	const u8 *p = buf;
	unsigned int rem = len;
	bool match = true;

	zs_obj_read_sg_begin(pool, handle, sg, len);
	for (s = sg; rem > 0; s = sg_next(s)) {
		unsigned int chunk;
		const void *cand;

		if (WARN_ON_ONCE(!s)) {
			match = false;
			break;
		}
		chunk = min(rem, s->length);
		cand = kmap_local_page(sg_page(s));
		if (memcmp(p, cand + s->offset, chunk) != 0)
			match = false;
		kunmap_local(cand);
		if (!match)
			break;
		p += chunk;
		rem -= chunk;
	}
	zs_obj_read_sg_end(pool, handle);

	return match;
}

int zram_dedup_cache_init(void)
{
	zram_dedup_cache = KMEM_CACHE(zram_dedup_entry, 0);
	if (!zram_dedup_cache)
		return -ENOMEM;
	return 0;
}

void zram_dedup_cache_destroy(void)
{
	kmem_cache_destroy(zram_dedup_cache);
	zram_dedup_cache = NULL;
}

int zram_dedup_init(struct zram *zram, unsigned long num_pages)
{
	struct zram_dedup *dedup;
	unsigned long nr_buckets;
	unsigned int i;

	dedup = kzalloc_obj(*dedup);
	if (!dedup)
		return -ENOMEM;

	nr_buckets = clamp(roundup_pow_of_two(max(num_pages >> 3, 1UL)),
			   1024UL, 524288UL);
	dedup->buckets = kvcalloc(nr_buckets, sizeof(*dedup->buckets),
				  GFP_KERNEL);
	if (!dedup->buckets) {
		kfree(dedup);
		return -ENOMEM;
	}

	dedup->nr_buckets = nr_buckets;
	dedup->bucket_mask = nr_buckets - 1;
	dedup->max_entries = min(num_pages, ZRAM_DEDUP_MAX_ENTRIES);
	if (!dedup->max_entries)
		dedup->max_entries = 1;

	for (i = 0; i < ZRAM_DEDUP_LOCK_SHARDS; i++)
		spin_lock_init(&dedup->locks[i]);

	atomic_set(&dedup->enabled, zram->dedup_enabled ? 1 : 0);
	zram->dedup = dedup;
	return 0;
}

void zram_dedup_destroy(struct zram *zram)
{
	struct zram_dedup *dedup = zram->dedup;

	if (!dedup)
		return;

	WARN_ON_ONCE(atomic64_read(&dedup->unique_entries) != 0);
	WARN_ON_ONCE(atomic64_read(&dedup->total_slots) != 0);

	zram->dedup = NULL;
	kvfree(dedup->buckets);
	kfree(dedup);
}

bool zram_dedup_enabled(struct zram *zram)
{
	struct zram_dedup *dedup = zram->dedup;

	return dedup && atomic_read(&dedup->enabled);
}

void zram_dedup_set_enabled(struct zram *zram, bool enable)
{
	struct zram_dedup *dedup = zram->dedup;

	if (dedup)
		atomic_set(&dedup->enabled, enable ? 1 : 0);
}

void zram_dedup_put_ref(struct zram *zram, struct zram_dedup_entry *entry)
{
	struct zram_dedup *dedup = zram->dedup;
	unsigned long bucket = zram_dedup_bucket(dedup, entry->checksum);
	unsigned int shard = zram_dedup_shard(bucket);

	if (!refcount_dec_and_lock(&entry->refcnt, &dedup->locks[shard]))
		return;

	hlist_del_init(&entry->node);
	spin_unlock(&dedup->locks[shard]);

	atomic64_dec(&dedup->unique_entries);
	atomic64_sub(entry->len, &dedup->unique_bytes);
	atomic64_sub(entry->len, &zram->stats.compr_data_size);
	zs_free(zram->mem_pool, entry->handle);
	kmem_cache_free(zram_dedup_cache, entry);
}

struct zram_dedup_entry *zram_dedup_find_and_get(struct zram *zram,
						 const void *buf,
						 unsigned int len,
						 u32 checksum, u16 flags)
{
	struct zram_dedup *dedup = zram->dedup;
	struct zram_dedup_entry *cands[ZRAM_DEDUP_MAX_CANDS];
	struct zram_dedup_entry *entry;
	unsigned long bucket;
	unsigned int shard;
	unsigned int nr_cands = 0;
	unsigned int i, j;

	if (!dedup || !atomic_read(&dedup->enabled))
		return NULL;

	bucket = zram_dedup_bucket(dedup, checksum);
	shard = zram_dedup_shard(bucket);

	spin_lock(&dedup->locks[shard]);
	hlist_for_each_entry(entry, &dedup->buckets[bucket], node) {
		if (entry->checksum != checksum || entry->len != len ||
		    entry->flags != flags)
			continue;
		if (!refcount_inc_not_zero(&entry->refcnt))
			continue;
		cands[nr_cands++] = entry;
		if (nr_cands == ZRAM_DEDUP_MAX_CANDS)
			break;
	}
	spin_unlock(&dedup->locks[shard]);

	for (i = 0; i < nr_cands; i++) {
		if (zram_dedup_match_obj(zram->mem_pool, cands[i]->handle,
					 buf, len)) {
			for (j = i + 1; j < nr_cands; j++)
				zram_dedup_put_ref(zram, cands[j]);
			return cands[i];
		}
		atomic64_inc(&dedup->hash_collisions);
		zram_dedup_put_ref(zram, cands[i]);
	}

	return NULL;
}

struct zram_dedup_entry *zram_dedup_insert(struct zram *zram,
					   unsigned long handle,
					   u32 checksum, unsigned int len,
					   u16 flags)
{
	struct zram_dedup *dedup = zram->dedup;
	struct zram_dedup_entry *entry;
	unsigned long bucket;
	unsigned int shard;

	if (!dedup || !atomic_read(&dedup->enabled))
		return NULL;

	if (atomic64_read(&dedup->unique_entries) >= dedup->max_entries) {
		atomic64_inc(&dedup->fallback_non_dedup);
		return NULL;
	}

	entry = kmem_cache_alloc(zram_dedup_cache, GFP_NOIO | __GFP_NOWARN);
	if (!entry) {
		atomic64_inc(&dedup->fallback_non_dedup);
		return NULL;
	}

	INIT_HLIST_NODE(&entry->node);
	entry->handle = handle;
	refcount_set(&entry->refcnt, 1);
	entry->checksum = checksum;
	entry->len = len;
	entry->flags = flags;

	/*
	 * Account physical unique storage before publishing the entry so
	 * compr_data_size stays synchronized with zsmalloc allocations and
	 * can never underflow on concurrent teardown.
	 */
	atomic64_inc(&dedup->unique_entries);
	atomic64_add(len, &dedup->unique_bytes);
	atomic64_add(len, &zram->stats.compr_data_size);

	bucket = zram_dedup_bucket(dedup, checksum);
	shard = zram_dedup_shard(bucket);
	spin_lock(&dedup->locks[shard]);
	hlist_add_head(&entry->node, &dedup->buckets[bucket]);
	spin_unlock(&dedup->locks[shard]);

	return entry;
}

void zram_dedup_slot_attach(struct zram *zram, struct zram_dedup_entry *entry,
			    bool is_hit)
{
	struct zram_dedup *dedup = zram->dedup;

	atomic64_inc(&dedup->total_slots);
	atomic64_add(entry->len, &dedup->total_bytes);
	if (is_hit)
		atomic64_inc(&dedup->dedup_hits);
}

void zram_dedup_slot_put(struct zram *zram, struct zram_dedup_entry *entry)
{
	struct zram_dedup *dedup = zram->dedup;

	atomic64_dec(&dedup->total_slots);
	atomic64_sub(entry->len, &dedup->total_bytes);
	zram_dedup_put_ref(zram, entry);
}

bool zram_dedup_try_detach_single(struct zram *zram,
				  struct zram_dedup_entry *entry)
{
	struct zram_dedup *dedup = zram->dedup;
	unsigned long bucket = zram_dedup_bucket(dedup, entry->checksum);
	unsigned int shard = zram_dedup_shard(bucket);
	bool detached = false;

	spin_lock(&dedup->locks[shard]);
	if (refcount_dec_if_one(&entry->refcnt)) {
		hlist_del_init(&entry->node);
		detached = true;
	}
	spin_unlock(&dedup->locks[shard]);

	if (!detached)
		return false;

	atomic64_dec(&dedup->total_slots);
	atomic64_sub(entry->len, &dedup->total_bytes);
	atomic64_dec(&dedup->unique_entries);
	atomic64_sub(entry->len, &dedup->unique_bytes);
	atomic64_sub(entry->len, &zram->stats.compr_data_size);
	zs_free(zram->mem_pool, entry->handle);
	kmem_cache_free(zram_dedup_cache, entry);
	return true;
}

ssize_t zram_dedup_stat_show(struct zram *zram, char *buf)
{
	struct zram_dedup *dedup = zram->dedup;
	s64 unique_entries = 0;
	s64 unique_bytes = 0;
	s64 total_slots = 0;
	s64 total_bytes = 0;
	s64 dup_pages = 0;
	s64 saved_bytes = 0;
	s64 dedup_hits = 0;
	s64 hash_collisions = 0;
	s64 fallback_non_dedup = 0;

	if (dedup) {
		unique_entries = atomic64_read(&dedup->unique_entries);
		unique_bytes = atomic64_read(&dedup->unique_bytes);
		total_slots = atomic64_read(&dedup->total_slots);
		total_bytes = atomic64_read(&dedup->total_bytes);
		dup_pages = max_t(s64, 0, total_slots - unique_entries);
		saved_bytes = max_t(s64, 0, total_bytes - unique_bytes);
		dedup_hits = atomic64_read(&dedup->dedup_hits);
		hash_collisions = atomic64_read(&dedup->hash_collisions);
		fallback_non_dedup = atomic64_read(&dedup->fallback_non_dedup);
	}

	return sysfs_emit(buf,
			  "%8lld %8lld %8lld %8lld %8lld %8lld %8lld\n",
			  unique_entries, dup_pages, saved_bytes, dedup_hits,
			  hash_collisions, unique_bytes, fallback_non_dedup);
}
