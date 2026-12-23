// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013-2020, The Linux Foundation. All rights reserved. */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/list.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/xarray.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "gsi_trans.h"
#include "ipa.h"
#include "ipa_cmd.h"
#include "ipa_ipacm.h"
#include "ipa_ipacm_header.h"
#include "ipa_ipacm_nat.h"
#include "ipa_ipacm_proc.h"
#include "ipa_ipacm_rule.h"
#include "ipa_ipacm_table.h"
#include "ipa_qmi.h"
#include "ipa_table.h"

#define IPA_IPACM_ROUTE_SLOTS		7
#define IPA_IPACM_FILTER_SLOTS		2
#define IPA_IPACM_ROUTE_TABLE_ID		0x40000000
#define IPA_IPACM_DEFAULT_ROUTE		"ipa_dflt_rt"
#define IPA_IPACM_DEFAULT_WAN_ROUTE	"ipa_dflt_wan_rt"
#define IPA_IPACM_DEFAULT_ROUTE_SLOTS	2
#define IPA_IPACM_RULE_HEADROOM		256
#define IPA_IPACM_RULE_ALIGN		128
#define IPA_IPACM_RULE_ID_MAX		511
#define IPA_IPACM_RULE_ID_EXPLICIT_MAX	1022
#define IPA_IPACM_RULE_PRIORITY		GENMASK_ULL(41, 32)
#define IPA_IPACM_RULE_ID		GENMASK_ULL(57, 48)
#define IPA_IPACM_ROUTE_DST		GENMASK_ULL(20, 16)
#define IPA_IPACM_ROUTE_SYSTEM		BIT_ULL(21)
#define IPA_IPACM_ROUTE_HEADER		GENMASK_ULL(30, 22)
#define IPA_IPACM_ROUTE_PROC_CTX		BIT_ULL(31)
#define IPA_IPACM_ROUTE_RETAIN		BIT_ULL(47)
#define IPA_IPACM_FILTER_ACTION		GENMASK_ULL(20, 16)
#define IPA_IPACM_FILTER_INDEX		GENMASK_ULL(25, 21)
#define IPA_IPACM_FILTER_RETAIN		BIT_ULL(26)
#define IPA_IPACM_FILTER_PDN		GENMASK_ULL(30, 27)
#define IPA_IPACM_FILTER_SET_METADATA	BIT_ULL(31)

static_assert(sizeof(struct ipa_ipacm_route_rule) == 164);
static_assert(sizeof(struct ipa_ipacm_route_add) == 176);
static_assert(sizeof(struct ipa_ipacm_route_modify) == 172);
static_assert(sizeof(struct ipa_ipacm_rule_delete) == 8);
static_assert(sizeof(struct ipa_ipacm_add_routes) == 44);
static_assert(sizeof(struct ipa_ipacm_rule_batch) == 12);
static_assert(sizeof(struct ipa_ipacm_route_table) == 40);
static_assert(sizeof(struct ipa_ipacm_filter_rule) == 356);
static_assert(sizeof(struct ipa_ipacm_filter_add) == 368);
static_assert(sizeof(struct ipa_ipacm_filter_modify) == 364);
static_assert(sizeof(struct ipa_ipacm_add_filters) == 16);
static_assert(sizeof(struct ipa_ipacm_add_filters_after) == 20);

struct ipa_ipacm_program {
	u8 data[IPA_IPACM_RULE_SIZE];
	u32 header_handle;
	u32 proc_handle;
	u16 size;
	bool max_priority;
	bool nat;
	bool ipv6ct;
};

struct ipa_ipacm_table_dma {
	void *addr;
	dma_addr_t dma;
	size_t size;
};

struct ipa_ipacm_modem_rule {
	struct ipa_ipacm_program *program;
	u16 id;
};

struct ipa_ipacm_modem_bank {
	DECLARE_BITMAP(ids, IPA_IPACM_RULE_ID_EXPLICIT_MAX + 1);
	unsigned int count;
	struct ipa_ipacm_modem_rule rules[];
};

struct ipa_ipacm_table_set;

struct ipa_ipacm_table_group {
	struct list_head rules;
	struct ipa_ipacm_table_set *set;
	struct ipa_ipacm_table_dma active;
	struct ipa_ipacm_table_dma next;
	struct ipa_ipacm_modem_bank *modem_active;
	struct ipa_ipacm_modem_bank *modem_next;
	DECLARE_BITMAP(ids, IPA_IPACM_RULE_ID_EXPLICIT_MAX + 1);
	char name[IPA_IPACM_NAME_MAX];
	u32 references;
	bool published;
};

struct ipa_ipacm_table_set {
	struct ipa_ipacm_table_group group[IPA_IPACM_ROUTE_SLOTS];
	struct ipa_ipacm_table_dma pointers;
};

struct ipa_ipacm_tables {
	struct ipa_ipacm_table_set route[IPA_IPACM_FAMILY_COUNT];
	struct ipa_ipacm_table_set filter[IPA_IPACM_FAMILY_COUNT];
	struct xarray rules;
	u32 next_handle;
	bool faulted;
	bool hardware_owned;
};

struct ipa_ipacm_table_entry {
	struct list_head list;
	struct ipa_ipacm_table_group *group;
	struct ipa_ipacm_program *active;
	struct ipa_ipacm_program *next;
	u32 handle;
	u16 id;
	bool editing;
	bool permanent;
	bool after_modem;
};

struct ipa_ipacm_table_edit {
	struct ipa_ipacm_table_entry *entry;
	struct ipa_ipacm_program *previous;
	bool was_active;
};

static int ipa_ipacm_table_init(struct ipa *ipa)
{
	struct ipa_ipacm_tables *tables;
	unsigned int i, j;

	if (ipa->ipacm_tables)
		return 0;
	if (ipa->route_count - ipa->modem_route_count != IPA_IPACM_ROUTE_SLOTS)
		return -EOPNOTSUPP;

	tables = kzalloc_obj(*tables);
	if (!tables)
		return -ENOMEM;

	xa_init_flags(&tables->rules, XA_FLAGS_ALLOC1);
	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++) {
		struct ipa_ipacm_table_set *route = &tables->route[i];
		struct ipa_ipacm_table_set *filter = &tables->filter[i];

		for (j = 0; j < ARRAY_SIZE(route->group); j++) {
			INIT_LIST_HEAD(&route->group[j].rules);
			route->group[j].set = route;
		}
		for (j = 0; j < ARRAY_SIZE(filter->group); j++) {
			INIT_LIST_HEAD(&filter->group[j].rules);
			filter->group[j].set = filter;
		}
	}
	ipa->ipacm_tables = tables;

	return 0;
}

static int ipa_ipacm_table_dma_alloc(struct ipa *ipa, struct ipa_ipacm_table_dma *mem,
				    size_t size)
{
	mem->addr = dma_alloc_coherent(ipa->dev, size, &mem->dma, GFP_KERNEL);
	if (!mem->addr)
		return -ENOMEM;
	mem->size = size;

	return 0;
}

static void ipa_ipacm_table_dma_free(struct ipa *ipa, struct ipa_ipacm_table_dma *mem)
{
	if (mem->addr)
		dma_free_coherent(ipa->dev, mem->size, mem->addr, mem->dma);
	*mem = (struct ipa_ipacm_table_dma) {};
}

static void ipa_ipacm_program_free(struct ipa *ipa, struct ipa_ipacm_program *program)
{
	if (program) {
		ipa_ipacm_header_unpin(ipa, program->header_handle);
		ipa_ipacm_proc_unpin(ipa, program->proc_handle);
		kfree(program);
	}
}

static void ipa_ipacm_modem_free(struct ipa *ipa, struct ipa_ipacm_modem_bank *bank)
{
	unsigned int i;

	if (!bank)
		return;
	for (i = 0; i < bank->count; i++)
		ipa_ipacm_program_free(ipa, bank->rules[i].program);
	kfree(bank);
}

static void ipa_ipacm_entry_free(struct ipa *ipa, struct ipa_ipacm_table_entry *entry)
{
	struct ipa_ipacm_table_group *group = entry->group;

	if (entry->active != entry->next)
		ipa_ipacm_program_free(ipa, entry->active);
	ipa_ipacm_program_free(ipa, entry->next);
	xa_erase(&ipa->ipacm_tables->rules, entry->handle);
	__clear_bit(entry->id, group->ids);
	list_del(&entry->list);
	if (list_empty(&group->rules) && !group->published)
		group->name[0] = '\0';
	kfree(entry);
}

bool ipa_ipacm_table_exit(struct ipa *ipa)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_entry *entry;
	unsigned int i, j;
	unsigned long handle;

	if (!tables)
		return true;
	if (tables->hardware_owned) {
		dev_err(ipa->dev, "IPA rule tables still active, retaining DMA memory\n");
		return false;
	}

	xa_for_each(&tables->rules, handle, entry)
		ipa_ipacm_entry_free(ipa, entry);
	xa_destroy(&tables->rules);
	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++) {
		struct ipa_ipacm_table_set *route = &tables->route[i];
		struct ipa_ipacm_table_set *filter = &tables->filter[i];

		for (j = 0; j < ARRAY_SIZE(route->group); j++) {
			ipa_ipacm_table_dma_free(ipa, &route->group[j].active);
			ipa_ipacm_table_dma_free(ipa, &route->group[j].next);
		}
		for (j = 0; j < IPA_IPACM_FILTER_SLOTS; j++) {
			struct ipa_ipacm_table_group *group = &filter->group[j];

			ipa_ipacm_table_dma_free(ipa, &group->active);
			ipa_ipacm_table_dma_free(ipa, &group->next);
			ipa_ipacm_modem_free(ipa, group->modem_active);
			if (group->modem_active != group->modem_next)
				ipa_ipacm_modem_free(ipa, group->modem_next);
		}
		ipa_ipacm_table_dma_free(ipa, &route->pointers);
		ipa_ipacm_table_dma_free(ipa, &filter->pointers);
	}
	kfree(tables);
	ipa->ipacm_tables = NULL;
	return true;
}

static struct ipa_ipacm_program *ipa_ipacm_route_compile(struct ipa *ipa, u32 ip,
							const struct ipa_ipacm_route_rule *rule)
{
	struct ipa_ipacm_program *program __free(kfree) = NULL;
	const struct ipa_endpoint *endpoint;
	struct ipa_ipacm_rule_eq eq;
	u64 header;
	u16 offset;
	int ret;

	endpoint = ipa_ipacm_client_endpoint(ipa, rule->dst);
	if (IS_ERR_OR_NULL(endpoint) || endpoint->toward_ipa ||
	    !FIELD_FIT(IPA_IPACM_ROUTE_DST, endpoint->endpoint_id))
		return ERR_PTR(-EINVAL);
	if (rule->coalesce)
		return ERR_PTR(-EOPNOTSUPP);
	if (rule->header && rule->proc_ctx)
		return ERR_PTR(-EINVAL);
	if (endpoint == ipa->name_map[IPA_ENDPOINT_UC_WLAN_RX] &&
	    !rule->header && !rule->proc_ctx && !rule->retain_header)
		return ERR_PTR(-EINVAL);
	if (rule->retain_header > 1 || rule->max_priority > 1 || rule->hashable > 1)
		return ERR_PTR(-EINVAL);

	ret = ipa_ipacm_rule_eq(ip, &rule->attrib, &eq, false);
	if (ret)
		return ERR_PTR(ret);

	program = kzalloc_obj(*program);
	if (!program)
		return ERR_PTR(-ENOMEM);
	ret = ipa_ipacm_rule_write(&eq, program->data + sizeof(__le64));
	if (ret < 0)
		return ERR_PTR(ret);
	program->size = sizeof(__le64) + ret;

	if (rule->proc_ctx)
		ret = ipa_ipacm_proc_pin(ipa, rule->proc_ctx, &offset);
	else
		ret = ipa_ipacm_header_pin(ipa, rule->header, &offset);
	if (ret)
		return ERR_PTR(ret);
	program->header_handle = rule->header;
	program->proc_handle = rule->proc_ctx;
	program->max_priority = rule->max_priority;

	header = eq.bitmap | (rule->proc_ctx ? IPA_IPACM_ROUTE_PROC_CTX : IPA_IPACM_ROUTE_SYSTEM) |
		 FIELD_PREP(IPA_IPACM_ROUTE_DST, endpoint->endpoint_id) |
		 FIELD_PREP(IPA_IPACM_ROUTE_HEADER, offset);
	if (rule->retain_header)
		header |= IPA_IPACM_ROUTE_RETAIN;
	put_unaligned_le64(header, program->data);

	return no_free_ptr(program);
}

static struct ipa_ipacm_table_entry *
ipa_ipacm_entry_add(struct ipa_ipacm_tables *tables, struct ipa_ipacm_table_group *group,
		    struct ipa_ipacm_program *program, struct list_head *after, unsigned int id)
{
	struct ipa_ipacm_table_entry *entry __free(kfree) = NULL;
	DECLARE_BITMAP(ids, IPA_IPACM_RULE_ID_EXPLICIT_MAX + 1);
	int ret;

	if (group->modem_next)
		bitmap_or(ids, group->ids, group->modem_next->ids, IPA_IPACM_RULE_ID_EXPLICIT_MAX + 1);
	else
		bitmap_copy(ids, group->ids, IPA_IPACM_RULE_ID_EXPLICIT_MAX + 1);

	if (id) {
		if (id > IPA_IPACM_RULE_ID_EXPLICIT_MAX || test_bit(id, ids))
			return ERR_PTR(-EINVAL);
	} else {
		id = find_next_zero_bit(ids, IPA_IPACM_RULE_ID_MAX + 1, 1);
		if (id > IPA_IPACM_RULE_ID_MAX)
			return ERR_PTR(-ENOSPC);
	}

	entry = kzalloc_obj(*entry);
	if (!entry)
		return ERR_PTR(-ENOMEM);
	ret = xa_alloc_cyclic(&tables->rules, &entry->handle, entry,
			      XA_LIMIT(1, IPA_IPACM_ROUTE_TABLE_ID - 1),
			      &tables->next_handle, GFP_KERNEL);
	if (ret < 0)
		return ERR_PTR(ret);

	__set_bit(id, group->ids);
	entry->id = id;
	entry->group = group;
	entry->next = program;
	list_add(&entry->list, after);

	return no_free_ptr(entry);
}

static struct ipa_ipacm_table_group *
ipa_ipacm_route_group(struct ipa *ipa, u32 ip, const char *name, bool add)
{
	struct ipa_ipacm_table_set *set = &ipa->ipacm_tables->route[ip];
	struct ipa_ipacm_table_group *available = NULL;
	struct ipa_ipacm_table_group *group;
	bool wan = !strcmp(name, IPA_IPACM_DEFAULT_WAN_ROUTE);
	unsigned int i;

	if (wan || !strcmp(name, IPA_IPACM_DEFAULT_ROUTE)) {
		const struct ipa_ipacm_route_rule rule = {
			.dst = wan ? IPA_IPACM_AP_WAN_CONSUMER : IPA_IPACM_AP_LAN_CONSUMER,
			.retain_header = !wan,
		};
		struct ipa_ipacm_program *program;
		struct ipa_ipacm_table_entry *entry;
		int ret;

		group = &set->group[wan];
		if (group->name[0])
			return group;
		if (wan) {
			/* Offset zero supplies the default QMAP bytes; hardware inserts the mux. */
			ret = ipa_ipacm_header_enable(ipa);
			if (ret)
				return ERR_PTR(ret);
		}
		program = ipa_ipacm_route_compile(ipa, ip, &rule);
		if (IS_ERR(program))
			return ERR_CAST(program);
		entry = ipa_ipacm_entry_add(ipa->ipacm_tables, group, program, &group->rules, 0);
		if (IS_ERR(entry)) {
			ipa_ipacm_program_free(ipa, program);
			return ERR_CAST(entry);
		}
		entry->permanent = true;
		strscpy(group->name, name);
		return group;
	}

	for (i = IPA_IPACM_DEFAULT_ROUTE_SLOTS; i < ARRAY_SIZE(set->group); i++) {
		group = &set->group[i];
		if (!strcmp(group->name, name))
			return group;
		if (!group->name[0] && !available)
			available = group;
	}
	if (!add)
		return ERR_PTR(-ENOENT);
	if (!available)
		return ERR_PTR(-ENOSPC);

	strscpy(available->name, name);
	return available;
}

static bool ipa_ipacm_group_dirty(struct ipa_ipacm_table_group *group)
{
	const struct ipa_ipacm_table_entry *entry;

	if (group->modem_active != group->modem_next)
		return true;
	list_for_each_entry(entry, &group->rules, list)
		if (!entry->next || entry->next != entry->active)
			return true;

	return false;
}

static u8 *ipa_ipacm_emit_rule(const struct ipa_ipacm_program *program, u16 id,
			      unsigned int *priority, u8 *data)
{
	u64 header = get_unaligned_le64(program->data);

	header |= FIELD_PREP(IPA_IPACM_RULE_ID, id);
	if (!program->max_priority)
		header |= FIELD_PREP(IPA_IPACM_RULE_PRIORITY, (*priority)++);
	put_unaligned_le64(header, data);
	memcpy(data + sizeof(header), program->data + sizeof(header), program->size - sizeof(header));

	return data + program->size;
}

static int ipa_ipacm_group_prepare(struct ipa *ipa, struct ipa_ipacm_table_group *group)
{
	const struct ipa_ipacm_modem_bank *modem = group->modem_next;
	const struct ipa_ipacm_table_entry *entry;
	unsigned int priority = 1;
	size_t size = 0;
	u8 *data;
	unsigned int i;
	int ret;

	list_for_each_entry(entry, &group->rules, list) {
		if (entry->next && entry->next != entry->active) {
			if (entry->next->nat && !ipa_ipacm_nat_ready(ipa))
				return -EAGAIN;
			if (entry->next->ipv6ct && !ipa_ipacm_ipv6ct_ready(ipa))
				return -EAGAIN;
		}
		if (entry->next)
			size += entry->next->size;
	}
	if (modem)
		for (i = 0; i < modem->count; i++) {
			const struct ipa_ipacm_program *program = modem->rules[i].program;

			size += program->size;
		}
	if (!size)
		return 0;

	/* Include the terminator and trailing hardware prefetch space. */
	size = ALIGN(size + sizeof(__le64) + IPA_IPACM_RULE_HEADROOM, IPA_IPACM_RULE_ALIGN);
	ret = ipa_ipacm_table_dma_alloc(ipa, &group->next, size);
	if (ret)
		return ret;
	data = group->next.addr;

	list_for_each_entry(entry, &group->rules, list)
		if (entry->next && !entry->after_modem)
			data = ipa_ipacm_emit_rule(entry->next, entry->id, &priority, data);
	if (modem)
		for (i = 0; i < modem->count; i++)
			data = ipa_ipacm_emit_rule(modem->rules[i].program, modem->rules[i].id,
						   &priority, data);
	list_for_each_entry(entry, &group->rules, list)
		if (entry->next && entry->after_modem)
			data = ipa_ipacm_emit_rule(entry->next, entry->id, &priority, data);

	return 0;
}

static void ipa_ipacm_group_activate(struct ipa *ipa, struct ipa_ipacm_table_group *group)
{
	struct ipa_ipacm_table_entry *entry, *next;

	ipa_ipacm_table_dma_free(ipa, &group->active);
	group->active = group->next;
	group->next = (struct ipa_ipacm_table_dma) {};
	group->published |= !!group->active.addr;
	if (group->modem_active != group->modem_next) {
		ipa_ipacm_modem_free(ipa, group->modem_active);
		group->modem_active = group->modem_next;
	}

	list_for_each_entry_safe(entry, next, &group->rules, list) {
		if (!entry->next) {
			ipa_ipacm_entry_free(ipa, entry);
			continue;
		}
		if (entry->active != entry->next)
			ipa_ipacm_program_free(ipa, entry->active);
		entry->active = entry->next;
	}
}

static int ipa_ipacm_filter_offset(struct ipa *ipa, bool ipv6, unsigned int slot)
{
	const struct ipa_endpoint *endpoint;

	endpoint = ipa->name_map[slot ? IPA_ENDPOINT_AP_MODEM_TX : IPA_ENDPOINT_UC_WLAN_TX];
	if (!endpoint)
		return -ENODEV;

	return ipa_table_rule_offset(ipa, true, ipv6, endpoint->endpoint_id, 1);
}

static int ipa_ipacm_publish(struct ipa *ipa, bool filter, unsigned long families)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_set *sets = filter ? tables->filter : tables->route;
	unsigned int slots = filter ? IPA_IPACM_FILTER_SLOTS : IPA_IPACM_ROUTE_SLOTS;
	unsigned long dirty[IPA_IPACM_FAMILY_COUNT] = {};
	int offsets[IPA_IPACM_FAMILY_COUNT][IPA_IPACM_ROUTE_SLOTS];
	unsigned int commands = 0;
	struct gsi_trans *trans;
	unsigned int ip, i;
	int ret;

	if (tables->faulted)
		return -EIO;
	for_each_set_bit(ip, &families, IPA_IPACM_FAMILY_COUNT) {
		struct ipa_ipacm_table_set *set = &sets[ip];
		__le64 *pointers;

		for (i = 0; i < slots; i++)
			if (ipa_ipacm_group_dirty(&set->group[i]))
				__set_bit(i, &dirty[ip]);
		if (!dirty[ip])
			continue;

		if (filter) {
			for_each_set_bit(i, &dirty[ip], slots) {
				ret = ipa_ipacm_filter_offset(ipa, ip == IPA_IPACM_IPV6, i);
				if (ret < 0)
					goto discard;
				offsets[ip][i] = ret;
				commands++;
			}
		} else {
			ret = ipa_table_rule_offset(ipa, false, ip == IPA_IPACM_IPV6,
						    ipa->modem_route_count, slots);
			if (ret < 0)
				goto discard;
			offsets[ip][0] = ret;
			commands++;
		}

		if (!set->pointers.addr) {
			ret = ipa_ipacm_table_dma_alloc(ipa, &set->pointers, sizeof(__le64) * slots);
			if (ret)
				goto discard;
		}
		pointers = set->pointers.addr;
		for (i = 0; i < slots; i++) {
			struct ipa_ipacm_table_group *group = &set->group[i];
			const struct ipa_ipacm_table_dma *bank = &group->active;

			if (test_bit(i, &dirty[ip])) {
				ret = ipa_ipacm_group_prepare(ipa, group);
				if (ret)
					goto discard;
				bank = &group->next;
			}
			pointers[i] = cpu_to_le64(bank->addr ? bank->dma : ipa->table_addr);
		}
	}
	if (!commands)
		return 0;

	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret < 0)
		goto discard;
	trans = ipa_cmd_trans_alloc(ipa, commands + 2);
	if (!trans) {
		pm_runtime_mark_last_busy(ipa->dev);
		pm_runtime_put_autosuspend(ipa->dev);
		ret = -EBUSY;
		goto discard;
	}

	dma_wmb();
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	for_each_set_bit(ip, &families, IPA_IPACM_FAMILY_COUNT) {
		struct ipa_ipacm_table_dma *mem = &sets[ip].pointers;

		if (!dirty[ip])
			continue;
		if (filter) {
			for_each_set_bit(i, &dirty[ip], slots)
				ipa_cmd_dma_shared_mem_add(trans, offsets[ip][i], sizeof(__le64),
							   mem->dma + i * sizeof(__le64), true);
		} else {
			ipa_cmd_dma_shared_mem_add(trans, offsets[ip][0], mem->size, mem->dma, true);
		}
	}
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ret = gsi_trans_commit_wait(trans);
	tables->hardware_owned = true;
	pm_runtime_mark_last_busy(ipa->dev);
	pm_runtime_put_autosuspend(ipa->dev);
	if (ret) {
		/* Either generation can still be in use until hardware shutdown. */
		tables->faulted = true;
		return ret;
	}

	for_each_set_bit(ip, &families, IPA_IPACM_FAMILY_COUNT)
		for_each_set_bit(i, &dirty[ip], slots)
			ipa_ipacm_group_activate(ipa, &sets[ip].group[i]);

	return 0;

discard:
	for_each_set_bit(ip, &families, IPA_IPACM_FAMILY_COUNT)
		for_each_set_bit(i, &dirty[ip], slots)
			ipa_ipacm_table_dma_free(ipa, &sets[ip].group[i].next);
	return ret;
}

int ipa_ipacm_table_quiesce(struct ipa *ipa)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	int ret;

	if (tables && tables->hardware_owned) {
		ret = ipa_table_clear_ipacm(ipa);
		if (ret)
			return ret;
		tables->hardware_owned = false;
	}

	return ipa_ipacm_nat_reset(ipa);
}

static void ipa_ipacm_edit_begin(struct ipa_ipacm_table_edit *edit,
				struct ipa_ipacm_table_entry *entry,
				struct ipa_ipacm_program *program)
{
	edit->entry = entry;
	edit->previous = entry->next;
	edit->was_active = entry->next == entry->active;

	entry->next = program;
	entry->editing = true;
}

static void ipa_ipacm_edit_finish(struct ipa *ipa, struct ipa_ipacm_table_edit *edit,
				 bool rollback)
{
	struct ipa_ipacm_table_entry *entry = edit->entry;

	if (rollback) {
		if (entry->active != entry->next)
			ipa_ipacm_program_free(ipa, entry->next);
		entry->next = edit->previous;
	} else if (!edit->was_active) {
		ipa_ipacm_program_free(ipa, edit->previous);
	}
	entry->editing = false;
	if (!entry->next && !entry->active)
		ipa_ipacm_entry_free(ipa, entry);
}

static struct ipa_ipacm_table_entry *ipa_ipacm_entry_find(struct ipa_ipacm_tables *tables,
							 struct ipa_ipacm_table_set *set,
							 u32 handle)
{
	struct ipa_ipacm_table_entry *entry = xa_load(&tables->rules, handle);

	if (!entry || entry->permanent || entry->editing || !entry->next ||
	    entry->group->set != set)
		return NULL;

	return entry;
}

static int ipa_ipacm_route_add(struct ipa *ipa, u32 ip, const char *name,
			      struct ipa_ipacm_route_add *request, struct ipa_ipacm_table_edit *edit)
{
	struct ipa_ipacm_table_group *group;
	struct ipa_ipacm_table_entry *entry;
	struct ipa_ipacm_program *program;
	struct list_head *after;

	if (request->at_rear > 1 ||
	    (request->at_rear && (!strcmp(name, IPA_IPACM_DEFAULT_ROUTE) ||
				  !strcmp(name, IPA_IPACM_DEFAULT_WAN_ROUTE))))
		return -EINVAL;
	program = ipa_ipacm_route_compile(ipa, ip, &request->rule);
	if (IS_ERR(program))
		return PTR_ERR(program);
	group = ipa_ipacm_route_group(ipa, ip, name, true);
	if (IS_ERR(group)) {
		ipa_ipacm_program_free(ipa, program);
		return PTR_ERR(group);
	}
	after = request->at_rear ? group->rules.prev : &group->rules;
	entry = ipa_ipacm_entry_add(ipa->ipacm_tables, group, NULL, after, 0);
	if (IS_ERR(entry)) {
		ipa_ipacm_program_free(ipa, program);
		if (list_empty(&group->rules) && !group->published)
			group->name[0] = '\0';
		return PTR_ERR(entry);
	}

	ipa_ipacm_edit_begin(edit, entry, program);
	request->handle = entry->handle;

	return 0;
}

static int ipa_ipacm_route_modify(struct ipa *ipa, u32 ip, struct ipa_ipacm_route_modify *request,
				 struct ipa_ipacm_table_edit *edit)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_entry *entry;
	struct ipa_ipacm_program *program;

	entry = ipa_ipacm_entry_find(tables, &tables->route[ip], request->handle);
	if (!entry)
		return -ENOENT;
	program = ipa_ipacm_route_compile(ipa, ip, &request->rule);
	if (IS_ERR(program))
		return PTR_ERR(program);
	ipa_ipacm_edit_begin(edit, entry, program);

	return 0;
}

static int ipa_ipacm_rule_delete(struct ipa_ipacm_tables *tables, struct ipa_ipacm_table_set *set,
				 struct ipa_ipacm_rule_delete *request,
				 struct ipa_ipacm_table_edit *edit)
{
	struct ipa_ipacm_table_entry *entry;

	entry = ipa_ipacm_entry_find(tables, set, request->handle);
	if (!entry)
		return -ENOENT;
	ipa_ipacm_edit_begin(edit, entry, NULL);

	return 0;
}

static int ipa_ipacm_filter_route(struct ipa *ipa, u32 ip,
				  const struct ipa_ipacm_filter_rule *rule)
{
	unsigned int first = ipa->modem_route_count;
	struct ipa_ipacm_table_group *group;
	u32 index;
	int ret;

	if (rule->action == IPA_IPACM_FILTER_EXCEPTION)
		return 0;
	if (rule->use_eq) {
		index = rule->route_index;
		if (index >= ipa->route_count)
			return -EINVAL;
		if (index < first)
			return index;
	} else {
		u32 handle = rule->route_handle - IPA_IPACM_ROUTE_TABLE_ID;
		u32 slot = handle - ip * IPA_IPACM_ROUTE_SLOTS;

		if (slot >= IPA_IPACM_ROUTE_SLOTS)
			return -EINVAL;
		index = first + slot;
	}
	group = &ipa->ipacm_tables->route[ip].group[index - first];
	if (!group->active.addr && index - first < IPA_IPACM_DEFAULT_ROUTE_SLOTS) {
		const char *name = index == first ? IPA_IPACM_DEFAULT_ROUTE : IPA_IPACM_DEFAULT_WAN_ROUTE;

		group = ipa_ipacm_route_group(ipa, ip, name, false);
		if (IS_ERR(group))
			return PTR_ERR(group);
		ret = ipa_ipacm_publish(ipa, false, BIT(ip));
		if (ret)
			return ret;
	}

	return group->active.addr ? index : -ENOENT;
}

static struct ipa_ipacm_program *ipa_ipacm_filter_compile(struct ipa *ipa, u32 ip,
							 const struct ipa_ipacm_filter_rule *rule,
							 bool modem)
{
	struct ipa_ipacm_program *program __free(kfree) = NULL;
	struct ipa_ipacm_rule_eq match;
	const struct ipa_ipacm_rule_eq *eq;
	u32 index;
	u64 header;
	bool nat;
	int ret;

	if (rule->action > IPA_IPACM_FILTER_EXCEPTION || rule->retain_header > 1 ||
	    rule->max_priority > 1 || rule->hashable > 1 || rule->use_eq > 1 ||
	    rule->set_metadata > 1 || rule->pdn_index >= IPA_IPACM_NAT_PDN_COUNT)
		return ERR_PTR(-EINVAL);
	if (rule->to_uc)
		return ERR_PTR(-EOPNOTSUPP);

	nat = rule->action == IPA_IPACM_FILTER_SRC_NAT || rule->action == IPA_IPACM_FILTER_DST_NAT;
	if (nat) {
		if (ip == IPA_IPACM_IPV4) {
			if (modem) {
				ret = ipa_ipacm_nat_prepare(ipa);
				if (ret)
					return ERR_PTR(ret);
			} else if (!ipa_ipacm_nat_ready(ipa)) {
				return ERR_PTR(-EAGAIN);
			}
		} else if (ip == IPA_IPACM_IPV6) {
			if (modem) {
				ret = ipa_ipacm_ipv6ct_prepare(ipa);
				if (ret)
					return ERR_PTR(ret);
			} else if (!ipa_ipacm_ipv6ct_ready(ipa)) {
				return ERR_PTR(-EAGAIN);
			}
		} else {
			return ERR_PTR(-EOPNOTSUPP);
		}
	}
	if (!nat && (rule->pdn_index || rule->set_metadata))
		return ERR_PTR(-EINVAL);

	ret = ipa_ipacm_filter_route(ipa, ip, rule);
	if (ret < 0)
		return ERR_PTR(ret);
	index = ret;
	if (rule->use_eq) {
		eq = &rule->eq;
	} else {
		ret = ipa_ipacm_rule_eq(ip, &rule->attrib, &match, false);
		if (ret)
			return ERR_PTR(ret);
		eq = &match;
	}

	program = kzalloc_obj(*program);
	if (!program)
		return ERR_PTR(-ENOMEM);
	ret = ipa_ipacm_rule_write(eq, program->data + sizeof(__le64));
	if (ret < 0)
		return ERR_PTR(ret);
	program->size = sizeof(__le64) + ret;
	program->max_priority = rule->max_priority;
	program->nat = nat && ip == IPA_IPACM_IPV4;
	program->ipv6ct = nat && ip == IPA_IPACM_IPV6;

	header = eq->bitmap | FIELD_PREP(IPA_IPACM_FILTER_ACTION, rule->action) |
		 FIELD_PREP(IPA_IPACM_FILTER_INDEX, index) |
		 FIELD_PREP(IPA_IPACM_FILTER_PDN, rule->pdn_index);
	if (rule->retain_header)
		header |= IPA_IPACM_FILTER_RETAIN;
	if (rule->set_metadata)
		header |= IPA_IPACM_FILTER_SET_METADATA;
	put_unaligned_le64(header, program->data);

	return no_free_ptr(program);
}

static int ipa_ipacm_modem_rule_compile(struct ipa *ipa, struct ipa_ipacm_table_group *group,
					struct ipa_ipacm_modem_bank *bank,
					const struct ipa_ipacm_ext_prop *prop)
{
	struct ipa_ipacm_filter_rule rule = {
		.action = prop->action,
		.route_index = prop->route_index,
		.eq = prop->eq,
		.retain_header = 1,
		.use_eq = 1,
		.hashable = prop->hashable,
	};
	struct ipa_ipacm_program *program;
	unsigned int id = prop->rule_id;

	if (id > IPA_IPACM_RULE_ID_EXPLICIT_MAX || test_bit(id, group->ids) || test_bit(id, bank->ids))
		return -EINVAL;

	program = ipa_ipacm_filter_compile(ipa, prop->ip, &rule, true);
	if (IS_ERR(program))
		return PTR_ERR(program);
	bank->rules[bank->count++] = (struct ipa_ipacm_modem_rule) {
		.program = program,
		.id = id,
	};
	__set_bit(id, bank->ids);

	return 0;
}

int ipa_ipacm_table_modem(struct ipa *ipa, const struct ipa_ipacm_ext_prop *rules, u32 count)
{
	struct ipa_ipacm_modem_bank *bank[IPA_IPACM_FAMILY_COUNT] = {};
	unsigned int num[IPA_IPACM_FAMILY_COUNT] = {};
	struct ipa_ipacm_table_group *group[IPA_IPACM_FAMILY_COUNT];
	unsigned int i;
	int ret;

	if (count > IPA_IPACM_RULE_ID_EXPLICIT_MAX || (!rules && count))
		return -EINVAL;
	ret = ipa_ipacm_table_init(ipa);
	if (ret)
		return ret;
	if (ipa->ipacm_tables->faulted)
		return -EIO;

	for (i = 0; i < count; i++) {
		if (rules[i].ip >= IPA_IPACM_FAMILY_COUNT)
			return -EINVAL;
		num[rules[i].ip]++;
	}
	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++) {
		group[i] = &ipa->ipacm_tables->filter[i].group[1];
		if (!num[i])
			continue;
		bank[i] = kzalloc_flex(*bank[i], rules, num[i]);
		if (!bank[i]) {
			ret = -ENOMEM;
			goto discard;
		}
	}
	for (i = 0; i < count; i++) {
		u32 ip = rules[i].ip;

		ret = ipa_ipacm_modem_rule_compile(ipa, group[ip], bank[ip], &rules[i]);
		if (ret)
			goto discard;
	}

	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++)
		group[i]->modem_next = bank[i];
	ret = ipa_ipacm_publish(ipa, true, GENMASK(IPA_IPACM_FAMILY_COUNT - 1, 0));
	if (!ret || ipa->ipacm_tables->faulted)
		return ret;

	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++)
		group[i]->modem_next = group[i]->modem_active;
discard:
	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++)
		ipa_ipacm_modem_free(ipa, bank[i]);
	return ret;
}

static struct ipa_ipacm_table_group *
ipa_ipacm_filter_group(struct ipa_ipacm_tables *tables, u32 ip, u32 client)
{
	struct ipa_ipacm_table_set *set = &tables->filter[ip];

	switch (client) {
	case IPA_IPACM_WLAN_PRODUCER:
		return &set->group[0];
	case IPA_IPACM_AP_WAN_PRODUCER:
		return &set->group[1];
	default:
		return ERR_PTR(-EOPNOTSUPP);
	}
}

static int ipa_ipacm_edits_complete(struct ipa *ipa, bool filter, u32 ip,
				    struct ipa_ipacm_table_edit *edits, unsigned int count,
				    bool commit, int ret)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	unsigned int i;

	/* Activation frees deleted entries, so clear the edit markers first. */
	for (i = 0; i < count; i++)
		if (edits[i].entry)
			edits[i].entry->editing = false;

	if (commit && !ret) {
		ret = ipa_ipacm_publish(ipa, filter, BIT(ip));
		if (!ret) {
			for (i = 0; i < count; i++)
				if (!edits[i].was_active)
					ipa_ipacm_program_free(ipa, edits[i].previous);
			return 0;
		}
	}

	for (i = 0; i < count; i++)
		if (edits[i].entry)
			ipa_ipacm_edit_finish(ipa, &edits[i], ret && !tables->faulted);
	return ret;
}

static int ipa_ipacm_route_batch(struct ipa *ipa, unsigned int op, void __user *arg)
{
	struct ipa_ipacm_table_edit *edits __free(kfree) = NULL;
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_add_routes add = {};
	struct ipa_ipacm_rule_batch batch;
	void *requests __free(kfree) = NULL;
	unsigned int count;
	size_t size;
	unsigned int i;
	int ret;

	if (op == IPA_IPACM_ADD_ROUTE) {
		if (copy_from_user(&add, arg, sizeof(add)))
			return -EFAULT;
		if (!add.name[0] || !memchr(add.name, '\0', sizeof(add.name)))
			return -EINVAL;
		batch.ip = add.ip;
		batch.commit = add.commit;
		batch.count = add.count;
		arg += sizeof(add);
		size = sizeof(struct ipa_ipacm_route_add);
	} else {
		if (copy_from_user(&batch, arg, sizeof(batch)))
			return -EFAULT;
		arg += sizeof(batch);
		size = op == IPA_IPACM_MODIFY_ROUTE ? sizeof(struct ipa_ipacm_route_modify) :
						    sizeof(struct ipa_ipacm_rule_delete);
	}
	count = batch.count;
	if (!count || batch.commit > 1 || batch.ip >= IPA_IPACM_FAMILY_COUNT)
		return -EINVAL;

	requests = memdup_user(arg, count * size);
	if (IS_ERR(requests))
		return PTR_ERR(no_free_ptr(requests));
	edits = kcalloc(count, sizeof(*edits), GFP_KERNEL);
	if (!edits)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		void *request = requests + i * size;

		if (op == IPA_IPACM_ADD_ROUTE) {
			struct ipa_ipacm_route_add *rule = request;

			rule->handle = 0;
			ret = ipa_ipacm_route_add(ipa, batch.ip, add.name, rule, &edits[i]);
			rule->status = ret ? -1 : 0;
		} else if (op == IPA_IPACM_MODIFY_ROUTE) {
			struct ipa_ipacm_route_modify *rule = request;

			ret = ipa_ipacm_route_modify(ipa, batch.ip, rule, &edits[i]);
			rule->status = ret ? -1 : 0;
		} else {
			struct ipa_ipacm_rule_delete *rule = request;

			ret = ipa_ipacm_rule_delete(tables, &tables->route[batch.ip], rule, &edits[i]);
			rule->status = ret ? -1 : 0;
		}
	}

	ret = copy_to_user(arg, requests, count * size) ? -EFAULT : 0;

	return ipa_ipacm_edits_complete(ipa, false, batch.ip, edits, count, batch.commit, ret);
}

static int ipa_ipacm_filter_add(struct ipa *ipa, u32 ip, struct ipa_ipacm_table_group *group,
			       struct ipa_ipacm_filter_add *request, struct ipa_ipacm_table_edit *edit,
			       struct list_head **position)
{
	struct ipa_ipacm_table_entry *entry;
	struct ipa_ipacm_program *program;
	struct list_head *after;

	if (!*position && request->at_rear > 1)
		return -EINVAL;
	program = ipa_ipacm_filter_compile(ipa, ip, &request->rule, false);
	if (IS_ERR(program))
		return PTR_ERR(program);

	after = *position;
	if (!after)
		after = request->at_rear ? group->rules.prev : &group->rules;
	entry = ipa_ipacm_entry_add(ipa->ipacm_tables, group, NULL, after, request->rule.rule_id);
	if (IS_ERR(entry)) {
		ipa_ipacm_program_free(ipa, program);
		return PTR_ERR(entry);
	}
	entry->after_modem = *position ? list_entry(*position, struct ipa_ipacm_table_entry,
						   list)->after_modem : request->at_rear;
	if (*position)
		*position = &entry->list;

	ipa_ipacm_edit_begin(edit, entry, program);
	request->handle = entry->handle;

	return 0;
}

static int ipa_ipacm_filter_modify(struct ipa *ipa, u32 ip,
				  struct ipa_ipacm_filter_modify *request,
				  struct ipa_ipacm_table_edit *edit)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_entry *entry;
	struct ipa_ipacm_program *program;

	entry = ipa_ipacm_entry_find(tables, &tables->filter[ip], request->handle);
	if (!entry)
		return -ENOENT;
	if (request->rule.rule_id && request->rule.rule_id != entry->id)
		return -EINVAL;
	program = ipa_ipacm_filter_compile(ipa, ip, &request->rule, false);
	if (IS_ERR(program))
		return PTR_ERR(program);

	ipa_ipacm_edit_begin(edit, entry, program);

	return 0;
}

static int ipa_ipacm_filter_batch(struct ipa *ipa, unsigned int op, void __user *arg)
{
	struct ipa_ipacm_table_edit *edits __free(kfree) = NULL;
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_group *group = NULL;
	struct list_head *position = NULL;
	struct ipa_ipacm_rule_batch batch;
	void *requests __free(kfree) = NULL;
	u32 endpoint = 0;
	u32 anchor = 0;
	size_t size;
	unsigned int i;
	int ret;

	switch (op) {
	case IPA_IPACM_ADD_FILTER: {
		struct ipa_ipacm_add_filters add;

		if (copy_from_user(&add, arg, sizeof(add)))
			return -EFAULT;
		if (add.global)
			return -EOPNOTSUPP;
		batch.ip = add.ip;
		batch.commit = add.commit;
		batch.count = add.count;
		endpoint = add.endpoint;
		arg += sizeof(add);
		size = sizeof(struct ipa_ipacm_filter_add);
		break;
	}
	case IPA_IPACM_ADD_FILTER_AFTER: {
		struct ipa_ipacm_add_filters_after add;

		if (copy_from_user(&add, arg, sizeof(add)))
			return -EFAULT;
		if (!add.handle)
			return -EINVAL;
		batch.ip = add.ip;
		batch.commit = add.commit;
		batch.count = add.count;
		endpoint = add.endpoint;
		anchor = add.handle;
		arg += sizeof(add);
		size = sizeof(struct ipa_ipacm_filter_add);
		break;
	}
	default:
		if (copy_from_user(&batch, arg, sizeof(batch)))
			return -EFAULT;
		arg += sizeof(batch);
		size = op == IPA_IPACM_MODIFY_FILTER ? sizeof(struct ipa_ipacm_filter_modify) :
						     sizeof(struct ipa_ipacm_rule_delete);
	}
	if (!batch.count || batch.commit > 1 || batch.ip >= IPA_IPACM_FAMILY_COUNT)
		return -EINVAL;

	if (op == IPA_IPACM_ADD_FILTER || op == IPA_IPACM_ADD_FILTER_AFTER) {
		struct ipa_ipacm_table_entry *entry;

		group = ipa_ipacm_filter_group(tables, batch.ip, endpoint);
		if (IS_ERR(group))
			return PTR_ERR(group);
		if (anchor) {
			entry = ipa_ipacm_entry_find(tables, group->set, anchor);
			if (!entry || entry->group != group)
				return -ENOENT;
			position = &entry->list;
		}
	}

	requests = memdup_user(arg, batch.count * size);
	if (IS_ERR(requests))
		return PTR_ERR(no_free_ptr(requests));
	edits = kcalloc(batch.count, sizeof(*edits), GFP_KERNEL);
	if (!edits)
		return -ENOMEM;

	for (i = 0; i < batch.count; i++) {
		void *request = requests + i * size;

		if (group) {
			struct ipa_ipacm_filter_add *rule = request;

			rule->handle = 0;
			ret = ipa_ipacm_filter_add(ipa, batch.ip, group, rule, &edits[i], &position);
			rule->status = ret ? -1 : 0;
		} else if (op == IPA_IPACM_MODIFY_FILTER) {
			struct ipa_ipacm_filter_modify *rule = request;

			ret = ipa_ipacm_filter_modify(ipa, batch.ip, rule, &edits[i]);
			rule->status = ret ? -1 : 0;
		} else {
			struct ipa_ipacm_rule_delete *rule = request;

			ret = ipa_ipacm_rule_delete(tables, &tables->filter[batch.ip], rule, &edits[i]);
			rule->status = ret ? -1 : 0;
		}
	}

	ret = copy_to_user(arg, requests, batch.count * size) ? -EFAULT : 0;

	return ipa_ipacm_edits_complete(ipa, true, batch.ip, edits, batch.count, batch.commit, ret);
}


static int ipa_ipacm_route_lookup(struct ipa *ipa, u32 ip, const char *name)
{
	struct ipa_ipacm_table_set *set = &ipa->ipacm_tables->route[ip];
	struct ipa_ipacm_table_group *group;
	int ret;

	group = ipa_ipacm_route_group(ipa, ip, name, false);
	if (IS_ERR(group))
		return PTR_ERR(group);
	if (!group->active.addr && group - set->group < IPA_IPACM_DEFAULT_ROUTE_SLOTS) {
		ret = ipa_ipacm_publish(ipa, false, BIT(ip));
		if (ret)
			return ret;
	}
	if (!group->active.addr)
		return -ENOENT;

	return group - set->group;
}

static int ipa_ipacm_route_get(struct ipa *ipa, void __user *arg, bool index)
{
	struct ipa_ipacm_route_table request;
	struct ipa_ipacm_table_group *group;
	int slot;

	if (copy_from_user(&request, arg, sizeof(request)))
		return -EFAULT;
	if (request.ip >= IPA_IPACM_FAMILY_COUNT || !request.name[0] ||
	    !memchr(request.name, '\0', sizeof(request.name)))
		return -EINVAL;
	slot = ipa_ipacm_route_lookup(ipa, request.ip, request.name);
	if (slot < 0)
		return slot;

	group = &ipa->ipacm_tables->route[request.ip].group[slot];
	if (index) {
		request.id = ipa->modem_route_count + slot;
	} else {
		if (group->references == U32_MAX)
			return -EOVERFLOW;
		request.id = IPA_IPACM_ROUTE_TABLE_ID + request.ip * IPA_IPACM_ROUTE_SLOTS + slot;
	}
	if (copy_to_user(arg, &request, sizeof(request)))
		return -EFAULT;
	if (!index)
		group->references++;

	return 0;
}

static int ipa_ipacm_route_put(struct ipa_ipacm_tables *tables, unsigned long id)
{
	struct ipa_ipacm_table_group *group;
	unsigned long handle = id - IPA_IPACM_ROUTE_TABLE_ID;
	unsigned int slots = IPA_IPACM_ROUTE_SLOTS;

	if (handle >= IPA_IPACM_FAMILY_COUNT * slots)
		return -EINVAL;
	group = &tables->route[handle / slots].group[handle % slots];
	if (!group->references)
		return -ENOENT;

	group->references--;

	return 0;
}

static void ipa_ipacm_set_reset(struct ipa *ipa, struct ipa_ipacm_table_set *set)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(set->group); i++) {
		struct ipa_ipacm_table_entry *entry, *next;

		list_for_each_entry_safe(entry, next, &set->group[i].rules, list) {
			if (entry->permanent)
				continue;
			if (!entry->active) {
				ipa_ipacm_entry_free(ipa, entry);
				continue;
			}
			if (entry->active != entry->next)
				ipa_ipacm_program_free(ipa, entry->next);
			entry->next = NULL;
		}
	}
}

int ipa_ipacm_table_cleanup(struct ipa *ipa)
{
	unsigned int family;
	int ret;

	if (!ipa->ipacm_tables)
		return 0;
	if (ipa->ipacm_tables->faulted)
		return -EIO;

	for (family = 0; family < IPA_IPACM_FAMILY_COUNT; family++) {
		ipa_ipacm_set_reset(ipa, &ipa->ipacm_tables->route[family]);
		ipa_ipacm_set_reset(ipa, &ipa->ipacm_tables->filter[family]);
	}

	ret = ipa_ipacm_publish(ipa, true,
				BIT(IPA_IPACM_IPV4) | BIT(IPA_IPACM_IPV6));
	if (ret)
		return ret;

	return ipa_ipacm_publish(ipa, false,
				 BIT(IPA_IPACM_IPV4) | BIT(IPA_IPACM_IPV6));
}

long ipa_ipacm_table_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			   void __user *argp, unsigned int ptr_size)
{
	int ret;

	switch (cmd) {
	case IPA_IPACM_COMMIT_ROUTE:
	case IPA_IPACM_RESET_ROUTE:
	case IPA_IPACM_COMMIT_FILTER:
	case IPA_IPACM_RESET_FILTER:
		if (arg >= IPA_IPACM_FAMILY_COUNT)
			return -EINVAL;
		break;
	case IPA_IPACM_PUT_ROUTE_TABLE:
		break;
	default:
		if (_IOC_DIR(cmd) != (_IOC_READ | _IOC_WRITE) || _IOC_SIZE(cmd) != ptr_size)
			return -ENOIOCTLCMD;
		switch (_IOC_NR(cmd)) {
		case IPA_IPACM_ADD_ROUTE:
		case IPA_IPACM_DEL_ROUTE:
		case IPA_IPACM_MODIFY_ROUTE:
		case IPA_IPACM_GET_ROUTE_TABLE:
		case IPA_IPACM_QUERY_ROUTE_INDEX:
		case IPA_IPACM_ADD_FILTER:
		case IPA_IPACM_ADD_FILTER_AFTER:
		case IPA_IPACM_MODIFY_FILTER:
		case IPA_IPACM_DEL_FILTER:
			break;
		default:
			return -ENOIOCTLCMD;
		}
	}

	ret = ipa_ipacm_table_init(ipa);
	if (ret)
		return ret;
	if (ipa->ipacm_tables->faulted)
		return -EIO;

	switch (cmd) {
	case IPA_IPACM_COMMIT_ROUTE:
		return ipa_ipacm_publish(ipa, false, BIT(arg));
	case IPA_IPACM_RESET_ROUTE:
		ipa_ipacm_set_reset(ipa, &ipa->ipacm_tables->route[arg]);
		return 0;
	case IPA_IPACM_COMMIT_FILTER:
		return ipa_ipacm_publish(ipa, true, BIT(arg));
	case IPA_IPACM_RESET_FILTER:
		ipa_ipacm_set_reset(ipa, &ipa->ipacm_tables->filter[arg]);
		return 0;
	case IPA_IPACM_PUT_ROUTE_TABLE:
		return ipa_ipacm_route_put(ipa->ipacm_tables, arg);
	}

	switch (_IOC_NR(cmd)) {
	case IPA_IPACM_ADD_ROUTE:
	case IPA_IPACM_DEL_ROUTE:
	case IPA_IPACM_MODIFY_ROUTE:
		return ipa_ipacm_route_batch(ipa, _IOC_NR(cmd), argp);
	case IPA_IPACM_ADD_FILTER:
	case IPA_IPACM_ADD_FILTER_AFTER:
	case IPA_IPACM_MODIFY_FILTER:
	case IPA_IPACM_DEL_FILTER:
		return ipa_ipacm_filter_batch(ipa, _IOC_NR(cmd), argp);
	case IPA_IPACM_GET_ROUTE_TABLE:
	case IPA_IPACM_QUERY_ROUTE_INDEX:
		return ipa_ipacm_route_get(ipa, argp, _IOC_NR(cmd) == IPA_IPACM_QUERY_ROUTE_INDEX);
	default:
		return -ENOIOCTLCMD;
	}
}
