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
#include "ipa_ipacm_rule.h"
#include "ipa_ipacm_table.h"
#include "ipa_table.h"

#define IPA_IPACM_ROUTE_SLOTS		7
#define IPA_IPACM_ROUTE_TABLE_ID		0x40000000
#define IPA_IPACM_DEFAULT_ROUTE		"ipa_dflt_rt"
#define IPA_IPACM_RULE_HEADROOM		256
#define IPA_IPACM_RULE_ALIGN		128
#define IPA_IPACM_RULE_ID_MAX		511
#define IPA_IPACM_RULE_PRIORITY		GENMASK_ULL(41, 32)
#define IPA_IPACM_RULE_ID		GENMASK_ULL(57, 48)
#define IPA_IPACM_ROUTE_DST		GENMASK_ULL(20, 16)
#define IPA_IPACM_ROUTE_SYSTEM		BIT_ULL(21)
#define IPA_IPACM_ROUTE_HEADER		GENMASK_ULL(30, 22)
#define IPA_IPACM_ROUTE_RETAIN		BIT_ULL(47)

static_assert(sizeof(struct ipa_ipacm_route_rule) == 164);
static_assert(sizeof(struct ipa_ipacm_route_add) == 176);
static_assert(sizeof(struct ipa_ipacm_route_modify) == 172);
static_assert(sizeof(struct ipa_ipacm_rule_delete) == 8);
static_assert(sizeof(struct ipa_ipacm_add_routes) == 44);
static_assert(sizeof(struct ipa_ipacm_rule_batch) == 12);
static_assert(sizeof(struct ipa_ipacm_route_table) == 40);

struct ipa_ipacm_program {
	u8 data[IPA_IPACM_RULE_SIZE];
	u32 header_handle;
	u16 size;
	bool max_priority;
};

struct ipa_ipacm_table_dma {
	void *addr;
	dma_addr_t dma;
	size_t size;
};

struct ipa_ipacm_table_set;

struct ipa_ipacm_table_group {
	struct list_head rules;
	struct ipa_ipacm_table_set *set;
	struct ipa_ipacm_table_dma active;
	struct ipa_ipacm_table_dma next;
	DECLARE_BITMAP(ids, IPA_IPACM_RULE_ID_MAX + 1);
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
	struct xarray rules;
	u32 next_handle;
	bool faulted;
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
		struct ipa_ipacm_table_set *set = &tables->route[i];

		for (j = 0; j < ARRAY_SIZE(set->group); j++) {
			INIT_LIST_HEAD(&set->group[j].rules);
			set->group[j].set = set;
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
		kfree(program);
	}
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

void ipa_ipacm_table_exit(struct ipa *ipa)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_entry *entry;
	unsigned int i, j;
	unsigned long handle;

	if (!tables)
		return;

	xa_for_each(&tables->rules, handle, entry)
		ipa_ipacm_entry_free(ipa, entry);
	xa_destroy(&tables->rules);
	for (i = 0; i < IPA_IPACM_FAMILY_COUNT; i++) {
		struct ipa_ipacm_table_set *set = &tables->route[i];

		for (j = 0; j < ARRAY_SIZE(set->group); j++) {
			ipa_ipacm_table_dma_free(ipa, &set->group[j].active);
			ipa_ipacm_table_dma_free(ipa, &set->group[j].next);
		}
		ipa_ipacm_table_dma_free(ipa, &set->pointers);
	}
	kfree(tables);
	ipa->ipacm_tables = NULL;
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
	if (rule->proc_ctx || rule->coalesce)
		return ERR_PTR(-EOPNOTSUPP);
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

	ret = ipa_ipacm_header_pin(ipa, rule->header, &offset);
	if (ret)
		return ERR_PTR(ret);
	program->header_handle = rule->header;
	program->max_priority = rule->max_priority;

	header = eq.bitmap | IPA_IPACM_ROUTE_SYSTEM |
		 FIELD_PREP(IPA_IPACM_ROUTE_DST, endpoint->endpoint_id) |
		 FIELD_PREP(IPA_IPACM_ROUTE_HEADER, offset);
	if (rule->retain_header)
		header |= IPA_IPACM_ROUTE_RETAIN;
	put_unaligned_le64(header, program->data);

	return no_free_ptr(program);
}

static struct ipa_ipacm_table_entry *
ipa_ipacm_entry_add(struct ipa_ipacm_tables *tables, struct ipa_ipacm_table_group *group,
		    struct ipa_ipacm_program *program, struct list_head *after)
{
	struct ipa_ipacm_table_entry *entry __free(kfree) = NULL;
	unsigned int id;
	int ret;

	id = find_next_zero_bit(group->ids, IPA_IPACM_RULE_ID_MAX + 1, 1);
	if (id > IPA_IPACM_RULE_ID_MAX)
		return ERR_PTR(-ENOSPC);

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
	struct ipa_ipacm_table_group *group = set->group;
	struct ipa_ipacm_table_group *available = NULL;
	unsigned int i;

	if (!strcmp(name, IPA_IPACM_DEFAULT_ROUTE)) {
		const struct ipa_ipacm_route_rule rule = {
			.dst = IPA_IPACM_AP_LAN_CONSUMER,
			.retain_header = 1,
		};
		struct ipa_ipacm_program *program;
		struct ipa_ipacm_table_entry *entry;

		if (group->name[0])
			return group;
		program = ipa_ipacm_route_compile(ipa, ip, &rule);
		if (IS_ERR(program))
			return ERR_CAST(program);
		entry = ipa_ipacm_entry_add(ipa->ipacm_tables, group, program, &group->rules);
		if (IS_ERR(entry)) {
			ipa_ipacm_program_free(ipa, program);
			return ERR_CAST(entry);
		}
		entry->permanent = true;
		strscpy(group->name, name);
		return group;
	}

	for (i = 1; i < ARRAY_SIZE(set->group); i++) {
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

	list_for_each_entry(entry, &group->rules, list)
		if (!entry->next || entry->next != entry->active)
			return true;

	return false;
}

static int ipa_ipacm_group_prepare(struct ipa *ipa, struct ipa_ipacm_table_group *group)
{
	const struct ipa_ipacm_table_entry *entry;
	unsigned int priority = 1;
	size_t size = 0;
	u8 *data;
	int ret;

	list_for_each_entry(entry, &group->rules, list)
		if (entry->next)
			size += entry->next->size;
	if (!size)
		return 0;

	/* Include the terminator and trailing hardware prefetch space. */
	size = ALIGN(size + sizeof(__le64) + IPA_IPACM_RULE_HEADROOM, IPA_IPACM_RULE_ALIGN);
	ret = ipa_ipacm_table_dma_alloc(ipa, &group->next, size);
	if (ret)
		return ret;
	data = group->next.addr;
	memset(data, 0, size);

	list_for_each_entry(entry, &group->rules, list) {
		const struct ipa_ipacm_program *program = entry->next;
		u64 header;

		if (!program)
			continue;
		header = get_unaligned_le64(program->data);
		header |= FIELD_PREP(IPA_IPACM_RULE_ID, entry->id);
		if (!program->max_priority)
			header |= FIELD_PREP(IPA_IPACM_RULE_PRIORITY, priority++);
		put_unaligned_le64(header, data);
		memcpy(data + sizeof(header), program->data + sizeof(header),
		       program->size - sizeof(header));
		data += program->size;
	}

	return 0;
}

static void ipa_ipacm_group_activate(struct ipa *ipa, struct ipa_ipacm_table_group *group)
{
	struct ipa_ipacm_table_entry *entry, *next;

	ipa_ipacm_table_dma_free(ipa, &group->active);
	group->active = group->next;
	group->next = (struct ipa_ipacm_table_dma) {};
	group->published |= !!group->active.addr;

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

static int ipa_ipacm_route_publish(struct ipa *ipa, u32 ip)
{
	struct ipa_ipacm_tables *tables = ipa->ipacm_tables;
	struct ipa_ipacm_table_set *set = &tables->route[ip];
	struct gsi_trans *trans;
	unsigned long dirty = 0;
	unsigned int i;
	__le64 *pointers;
	int offset;
	int ret;

	for (i = 0; i < ARRAY_SIZE(set->group); i++)
		if (ipa_ipacm_group_dirty(&set->group[i]))
			__set_bit(i, &dirty);
	if (!dirty)
		return 0;

	offset = ipa_table_rule_offset(ipa, false, ip == IPA_IPACM_IPV6,
				       ipa->modem_route_count, ARRAY_SIZE(set->group));
	if (offset < 0)
		return offset;
	if (!set->pointers.addr) {
		ret = ipa_ipacm_table_dma_alloc(ipa, &set->pointers,
					       sizeof(__le64) * ARRAY_SIZE(set->group));
		if (ret)
			return ret;
	}

	pointers = set->pointers.addr;
	for (i = 0; i < ARRAY_SIZE(set->group); i++) {
		struct ipa_ipacm_table_group *group = &set->group[i];
		const struct ipa_ipacm_table_dma *bank = &group->active;

		if (test_bit(i, &dirty)) {
			ret = ipa_ipacm_group_prepare(ipa, group);
			if (ret)
				goto discard;
			bank = &group->next;
		}
		pointers[i] = cpu_to_le64(bank->addr ? bank->dma : ipa->table_addr);
	}

	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret < 0)
		goto discard;
	trans = ipa_cmd_trans_alloc(ipa, 3);
	if (!trans) {
		pm_runtime_put_autosuspend(ipa->dev);
		ret = -EBUSY;
		goto discard;
	}

	dma_wmb();
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ipa_cmd_dma_shared_mem_add(trans, offset, set->pointers.size, set->pointers.dma, true);
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ret = gsi_trans_commit_wait(trans);
	pm_runtime_put_autosuspend(ipa->dev);
	if (ret) {
		/* Either generation can still be in use until hardware shutdown. */
		tables->faulted = true;
		return ret;
	}

	for_each_set_bit(i, &dirty, ARRAY_SIZE(set->group))
		ipa_ipacm_group_activate(ipa, &set->group[i]);

	return 0;

discard:
	for_each_set_bit(i, &dirty, ARRAY_SIZE(set->group))
		ipa_ipacm_table_dma_free(ipa, &set->group[i].next);
	return ret;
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
	    (request->at_rear && !strcmp(name, IPA_IPACM_DEFAULT_ROUTE)))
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
	entry = ipa_ipacm_entry_add(ipa->ipacm_tables, group, NULL, after);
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

	/* Activation frees deleted entries, so clear the edit markers first. */
	for (i = 0; i < count; i++)
		if (edits[i].entry)
			edits[i].entry->editing = false;

	if (batch.commit && !ret) {
		ret = ipa_ipacm_route_publish(ipa, batch.ip);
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

static int ipa_ipacm_route_lookup(struct ipa *ipa, u32 ip, const char *name)
{
	struct ipa_ipacm_table_set *set = &ipa->ipacm_tables->route[ip];
	struct ipa_ipacm_table_group *group;
	int ret;

	group = ipa_ipacm_route_group(ipa, ip, name, false);
	if (IS_ERR(group))
		return PTR_ERR(group);
	if (!group->active.addr && group == set->group) {
		ret = ipa_ipacm_route_publish(ipa, ip);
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

long ipa_ipacm_table_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			   void __user *argp, unsigned int ptr_size)
{
	int ret;

	switch (cmd) {
	case IPA_IPACM_COMMIT_ROUTE:
	case IPA_IPACM_RESET_ROUTE:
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
		return ipa_ipacm_route_publish(ipa, arg);
	case IPA_IPACM_RESET_ROUTE:
		ipa_ipacm_set_reset(ipa, &ipa->ipacm_tables->route[arg]);
		return 0;
	case IPA_IPACM_PUT_ROUTE_TABLE:
		return ipa_ipacm_route_put(ipa->ipacm_tables, arg);
	}

	switch (_IOC_NR(cmd)) {
	case IPA_IPACM_ADD_ROUTE:
	case IPA_IPACM_DEL_ROUTE:
	case IPA_IPACM_MODIFY_ROUTE:
		return ipa_ipacm_route_batch(ipa, _IOC_NR(cmd), argp);
	case IPA_IPACM_GET_ROUTE_TABLE:
	case IPA_IPACM_QUERY_ROUTE_INDEX:
		return ipa_ipacm_route_get(ipa, argp, _IOC_NR(cmd) == IPA_IPACM_QUERY_ROUTE_INDEX);
	default:
		return -ENOIOCTLCMD;
	}
}
