// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2012-2020, The Linux Foundation. All rights reserved. */

#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "gsi_trans.h"
#include "ipa.h"
#include "ipa_cmd.h"
#include "ipa_ipacm_header.h"
#include "ipa_ipacm_proc.h"
#include "ipa_mem.h"

#define IPA_IPACM_PROC_SIZE		32
#define IPA_IPACM_PROC_SLOTS		16
#define IPA_IPACM_PROC_TLV_ADD		1
#define IPA_IPACM_PROC_TLV_CMD		3
#define IPA_IPACM_PROC_UC_ETHII		9

static_assert(sizeof(struct ipa_ipacm_proc_add) == 36);
static_assert(offsetof(struct ipa_ipacm_proc_add, handle) == 8);

struct ipa_ipacm_proc_slot {
	__le32 add;
	__le32 address_low;
	__le32 address_high;
	__le32 command;
	__le32 end;
	__le32 reserved[3];
};

static_assert(sizeof(struct ipa_ipacm_proc_slot) == IPA_IPACM_PROC_SIZE);

struct ipa_ipacm_proc_memory {
	struct ipa_ipacm_proc_slot slots[IPA_IPACM_PROC_SLOTS];
	u8 headers[IPA_IPACM_PROC_SLOTS][IPA_IPACM_HDR_MAX_LEN];
};

struct ipa_ipacm_proc_record {
	u32 handle;
	u32 header;
	u32 references;
	u8 type;
	u8 length;
	bool deleted;
	bool published;
};

struct ipa_ipacm_proc_contexts {
	struct ipa_ipacm_proc_memory *memory;
	dma_addr_t dma;
	const struct ipa_mem *region;
	u32 last_handle;
	u16 base;
	bool faulted;
	struct ipa_ipacm_proc_record records[IPA_IPACM_PROC_SLOTS];
};

static int ipa_ipacm_proc_init(struct ipa *ipa)
{
	struct ipa_ipacm_proc_contexts *contexts;
	const struct ipa_mem *region;
	const struct ipa_mem *modem;
	unsigned int offset;

	if (ipa->ipacm_proc)
		return 0;
	region = ipa_mem_find(ipa, IPA_MEM_AP_PROC_CTX);
	modem = ipa_mem_find(ipa, IPA_MEM_MODEM_PROC_CTX);
	if (!region || !modem || region->offset < modem->offset + modem->size ||
	    region->size != sizeof(contexts->memory->slots))
		return -EOPNOTSUPP;
	offset = region->offset - modem->offset;
	if (!IS_ALIGNED(offset, IPA_IPACM_PROC_SIZE))
		return -EINVAL;

	contexts = kzalloc_obj(*contexts);
	if (!contexts)
		return -ENOMEM;
	contexts->memory = dma_alloc_coherent(ipa->dev, sizeof(*contexts->memory),
					      &contexts->dma, GFP_KERNEL);
	if (!contexts->memory) {
		kfree(contexts);
		return -ENOMEM;
	}
	contexts->region = region;
	contexts->base = offset / IPA_IPACM_PROC_SIZE;
	ipa->ipacm_proc = contexts;

	return 0;
}

static struct ipa_ipacm_proc_record *ipa_ipacm_proc_lookup(struct ipa_ipacm_proc_contexts *contexts,
							   u32 handle)
{
	unsigned int i;

	if (!contexts || !handle)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(contexts->records); i++)
		if (contexts->records[i].handle == handle)
			return &contexts->records[i];

	return NULL;
}

int ipa_ipacm_proc_pin(struct ipa *ipa, u32 handle, u16 *slot)
{
	struct ipa_ipacm_proc_contexts *contexts = ipa->ipacm_proc;
	struct ipa_ipacm_proc_record *record = ipa_ipacm_proc_lookup(contexts, handle);

	if (!record || record->deleted || !record->published)
		return -ENOENT;
	if (contexts->faulted)
		return -EIO;
	if (record->references == U32_MAX)
		return -EOVERFLOW;

	record->references++;
	*slot = contexts->base + (record - contexts->records);

	return 0;
}

void ipa_ipacm_proc_unpin(struct ipa *ipa, u32 handle)
{
	struct ipa_ipacm_proc_record *record = ipa_ipacm_proc_lookup(ipa->ipacm_proc, handle);

	if (record)
		record->references--;
}

static void ipa_ipacm_proc_erase(struct ipa *ipa, struct ipa_ipacm_proc_record *record)
{
	ipa_ipacm_header_unpin(ipa, record->header);
	*record = (struct ipa_ipacm_proc_record) {};
}

void ipa_ipacm_proc_exit(struct ipa *ipa)
{
	struct ipa_ipacm_proc_contexts *contexts = ipa->ipacm_proc;
	unsigned int i;

	if (!contexts)
		return;
	for (i = 0; i < ARRAY_SIZE(contexts->records); i++)
		ipa_ipacm_proc_erase(ipa, &contexts->records[i]);
	dma_free_coherent(ipa->dev, sizeof(*contexts->memory), contexts->memory, contexts->dma);
	kfree(contexts);
	ipa->ipacm_proc = NULL;
}

static bool ipa_ipacm_proc_live(const struct ipa_ipacm_proc_record *record)
{
	return record->handle && (!record->deleted || record->references);
}

int ipa_ipacm_proc_publish(struct ipa *ipa)
{
	struct ipa_ipacm_proc_contexts *contexts = ipa->ipacm_proc;
	struct ipa_ipacm_proc_memory *memory;
	struct gsi_trans *trans;
	unsigned int i;
	int ret;

	if (!contexts)
		return 0;
	if (contexts->faulted)
		return -EIO;

	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret < 0)
		return ret;
	trans = ipa_cmd_trans_alloc(ipa, 3);
	if (!trans) {
		pm_runtime_mark_last_busy(ipa->dev);
		pm_runtime_put_autosuspend(ipa->dev);
		return -EBUSY;
	}

	memory = contexts->memory;
	memset(memory->slots, 0, sizeof(memory->slots));
	for (i = 0; i < ARRAY_SIZE(contexts->records); i++) {
		const struct ipa_ipacm_proc_record *record = &contexts->records[i];
		struct ipa_ipacm_proc_slot *slot = &memory->slots[i];
		dma_addr_t addr;

		if (!ipa_ipacm_proc_live(record))
			continue;

		/* Each published context has its own stable header bytes. */
		addr = contexts->dma + offsetof(struct ipa_ipacm_proc_memory, headers) +
		       i * sizeof(memory->headers[0]);
		slot->add = cpu_to_le32(IPA_IPACM_PROC_TLV_ADD | (2 << 8) |
					((u32)record->length << 16));
		slot->address_low = cpu_to_le32(lower_32_bits(addr));
		slot->address_high = cpu_to_le32(upper_32_bits(addr));
		if (record->type == IPA_IPACM_PROC_ETHII_TO_ETHII)
			slot->command = cpu_to_le32(IPA_IPACM_PROC_TLV_CMD |
						    (IPA_IPACM_PROC_UC_ETHII << 16));
	}

	dma_wmb();
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ipa_cmd_dma_shared_mem_add(trans, contexts->region->offset, sizeof(memory->slots),
				   contexts->dma, true);
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ret = gsi_trans_commit_wait(trans);
	pm_runtime_mark_last_busy(ipa->dev);
	pm_runtime_put_autosuspend(ipa->dev);
	if (ret) {
		contexts->faulted = true;
		return ret;
	}

	for (i = 0; i < ARRAY_SIZE(contexts->records); i++) {
		struct ipa_ipacm_proc_record *record = &contexts->records[i];

		if (ipa_ipacm_proc_live(record))
			record->published = true;
		else if (record->handle)
			ipa_ipacm_proc_erase(ipa, record);
	}

	return 0;
}

void ipa_ipacm_proc_reset(struct ipa *ipa)
{
	struct ipa_ipacm_proc_contexts *contexts = ipa->ipacm_proc;
	unsigned int i;

	if (contexts)
		for (i = 0; i < ARRAY_SIZE(contexts->records); i++)
			contexts->records[i].deleted = true;
}

static int ipa_ipacm_proc_add(struct ipa *ipa, struct ipa_ipacm_proc_add *request)
{
	struct ipa_ipacm_proc_contexts *contexts = ipa->ipacm_proc;
	const struct ipa_ipacm_header *header;
	unsigned int i;

	request->handle = 0;
	if (request->type > IPA_IPACM_PROC_ETHII_TO_ETHII ||
	    memchr_inv(request->params, 0, sizeof(request->params)))
		return -EOPNOTSUPP;
	if (contexts->last_handle == U32_MAX)
		return -ENOSPC;
	for (i = 0; i < ARRAY_SIZE(contexts->records); i++)
		if (!contexts->records[i].handle)
			break;
	if (i == ARRAY_SIZE(contexts->records))
		return -ENOSPC;

	header = ipa_ipacm_header_pin_data(ipa, request->header);
	if (IS_ERR(header))
		return PTR_ERR(header);

	memcpy(contexts->memory->headers[i], header->data, header->length);
	request->handle = ++contexts->last_handle;
	contexts->records[i] = (struct ipa_ipacm_proc_record) {
		.handle = request->handle,
		.header = request->header,
		.length = header->length,
		.type = request->type,
	};

	return 0;
}

static int ipa_ipacm_proc_del(struct ipa *ipa, const struct ipa_ipacm_header_delete *request)
{
	struct ipa_ipacm_proc_record *record = ipa_ipacm_proc_lookup(ipa->ipacm_proc, request->handle);

	if (!record || record->deleted)
		return -ENOENT;

	record->deleted = true;
	return 0;
}

int ipa_ipacm_proc_batch(struct ipa *ipa, void __user *arg, bool add)
{
	struct ipa_ipacm_header_batch batch;
	void *requests __free(kfree) = NULL;
	struct ipa_ipacm_proc_contexts *contexts;
	unsigned int i;
	size_t size;
	int first_err = 0;
	bool changed = false;
	int ret;

	if (copy_from_user(&batch, arg, sizeof(batch)))
		return -EFAULT;
	if (!batch.count || batch.commit > 1)
		return -EINVAL;

	if (add) {
		ret = ipa_ipacm_proc_init(ipa);
		if (ret)
			return ret;
	}
	contexts = ipa->ipacm_proc;
	if (!contexts)
		return -ENOENT;
	if (contexts->faulted)
		return -EIO;

	size = add ? sizeof(struct ipa_ipacm_proc_add) : sizeof(struct ipa_ipacm_header_delete);
	arg += sizeof(batch);
	requests = memdup_user(arg, batch.count * size);
	if (IS_ERR(requests))
		return PTR_ERR(no_free_ptr(requests));

	for (i = 0; i < batch.count; i++) {
		void *entry = requests + i * size;

		if (add) {
			struct ipa_ipacm_proc_add *request = entry;

			ret = ipa_ipacm_proc_add(ipa, request);
			request->status = ret ? -1 : 0;
		} else {
			struct ipa_ipacm_header_delete *request = entry;

			ret = ipa_ipacm_proc_del(ipa, request);
			request->status = ret ? -1 : 0;
		}
		if (!ret)
			changed = true;
		else if (!first_err)
			first_err = ret;
	}

	if (copy_to_user(arg, requests, batch.count * size))
		ret = -EFAULT;
	else if (!changed)
		return first_err;
	else
		ret = batch.commit ? ipa_ipacm_proc_publish(ipa) : 0;
	if (!ret)
		return 0;

	for (i = 0; i < batch.count; i++) {
		void *entry = requests + i * size;
		struct ipa_ipacm_proc_record *record;

		if (add) {
			const struct ipa_ipacm_proc_add *request = entry;

			if (request->status)
				continue;
			record = ipa_ipacm_proc_lookup(contexts, request->handle);
			ipa_ipacm_proc_erase(ipa, record);
		} else {
			const struct ipa_ipacm_header_delete *request = entry;

			if (request->status)
				continue;
			record = ipa_ipacm_proc_lookup(contexts, request->handle);
			record->deleted = false;
		}
	}

	return ret;
}
