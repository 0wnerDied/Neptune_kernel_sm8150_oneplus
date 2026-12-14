// SPDX-License-Identifier: GPL-2.0-only
/* WCN3990 allocation sizes from the SM8150 CNSS driver. */

#include <linux/hashtable.h>
#include <linux/init.h>
#include <linux/oneplus/guacamole.h>
#include <linux/slab.h>
#include <net/cnss_prealloc.h>

struct cnss_buffer {
	struct hlist_node node;
	unsigned long busy;
	size_t size;
	void *data;
};

static struct cnss_buffer buffers[] = {
	[0 ... 7]   = { .size = SZ_8K },
	[8 ... 49]  = { .size = SZ_16K },
	[50 ... 66] = { .size = SZ_32K },
	[67 ... 70] = { .size = SZ_64K },
	[71 ... 72] = { .size = SZ_128K },
};

/* QDF also passes ordinary allocations to put(). */
static DEFINE_HASHTABLE(cnss_by_addr, 7);
static bool ready;

static bool cnss_pool_ready(void)
{
	/* Pair with publication of the buffers and the immutable address index. */
	return smp_load_acquire(&ready);
}

void *wcnss_prealloc_get(size_t size)
{
	unsigned int i;

	if (size <= WCNSS_PRE_ALLOC_GET_THRESHOLD || size > SZ_128K || !cnss_pool_ready())
		return NULL;

	for (i = 0; i < ARRAY_SIZE(buffers); i++) {
		struct cnss_buffer *buf = &buffers[i];

		if (buf->size >= size && buf->data && !test_and_set_bit_lock(0, &buf->busy))
			return buf->data;
	}

	return NULL;
}

bool wcnss_prealloc_put(void *ptr)
{
	struct cnss_buffer *buf;

	if (!cnss_pool_ready())
		return false;

	hash_for_each_possible(cnss_by_addr, buf, node, (unsigned long)ptr) {
		if (buf->data != ptr)
			continue;
		clear_bit_unlock(0, &buf->busy);
		return true;
	}

	return false;
}

static int __init cnss_prealloc_init(void)
{
	unsigned int i;

	if (!oneplus_sm8150_machine())
		return 0;

	/* The built-in WLAN driver retains its reserve across modem restarts. */
	for (i = 0; i < ARRAY_SIZE(buffers); i++) {
		struct cnss_buffer *buf = &buffers[i];

		buf->data = kmalloc(buf->size, GFP_KERNEL | __GFP_NORETRY | __GFP_NOWARN);
		if (buf->data)
			hash_add(cnss_by_addr, &buf->node, (unsigned long)buf->data);
	}
	/* Readers may start using the pool once both lookups are valid. */
	smp_store_release(&ready, true);
	return 0;
}
subsys_initcall(cnss_prealloc_init);
