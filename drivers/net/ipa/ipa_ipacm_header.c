// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2012-2020, The Linux Foundation. All rights reserved. */

#include <linux/bitmap.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "gsi_trans.h"
#include "ipa.h"
#include "ipa_cmd.h"
#include "ipa_ipacm.h"
#include "ipa_ipacm_header.h"
#include "ipa_ipacm_proc.h"
#include "ipa_ipacm_rmnet.h"

#define IPA_IPACM_HDR_BANK_SIZE	0x800
#define IPA_IPACM_HDR_WORDS	(IPA_IPACM_HDR_BANK_SIZE / sizeof(u32))
#define IPA_IPACM_HDR_L2_TYPES	4

static_assert(sizeof(struct ipa_ipacm_header_add) == 184);
static_assert(offsetof(struct ipa_ipacm_header_add, handle) == 172);
static_assert(sizeof(struct ipa_ipacm_header_delete) == 8);
static_assert(sizeof(struct ipa_ipacm_header_batch) == 4);
static_assert(sizeof(struct ipa_ipacm_header_handle) == 36);

struct ipa_ipacm_hdr_record {
	struct ipa_ipacm_header header;
	u32 references;
	u32 rule_references;
	u16 word;
	bool deleted;
	bool published;
	bool wlan_template;
};

struct ipa_ipacm_headers {
	struct xarray records;
	DECLARE_BITMAP(words, IPA_IPACM_HDR_WORDS);
	void *banks;
	dma_addr_t dma;
	u32 next_handle;
	u8 active;
	bool active_valid;
	bool faulted;
};

static int ipa_ipacm_header_init(struct ipa *ipa)
{
	struct ipa_ipacm_headers *headers;

	if (ipa->ipacm_headers)
		return 0;
	headers = kzalloc_obj(*headers);
	if (!headers)
		return -ENOMEM;
	xa_init_flags(&headers->records, XA_FLAGS_ALLOC1);
	/* The exception route reads header offset zero. */
	__set_bit(0, headers->words);
	ipa->ipacm_headers = headers;
	return 0;
}

static void ipa_ipacm_header_erase(struct ipa_ipacm_headers *headers, u32 handle)
{
	struct ipa_ipacm_hdr_record *record = xa_erase(&headers->records, handle);

	if (record) {
		bitmap_clear(headers->words, record->word,
			     DIV_ROUND_UP(record->header.length, sizeof(u32)));
		kfree(record);
	}
}

void ipa_ipacm_header_exit(struct ipa *ipa)
{
	struct ipa_ipacm_headers *headers = ipa->ipacm_headers;
	struct ipa_ipacm_hdr_record *record;
	unsigned long handle;

	ipa_ipacm_proc_exit(ipa);
	if (!headers)
		return;
	xa_for_each(&headers->records, handle, record)
		kfree(record);
	xa_destroy(&headers->records);
	if (headers->banks)
		dma_free_coherent(ipa->dev, 2 * IPA_IPACM_HDR_BANK_SIZE,
				  headers->banks, headers->dma);
	kfree(headers);
	ipa->ipacm_headers = NULL;
}

static struct ipa_ipacm_hdr_record *ipa_ipacm_header_named(struct ipa_ipacm_headers *headers,
								  const char *name, u32 *index)
{
	struct ipa_ipacm_hdr_record *record;
	unsigned long handle;

	if (!headers)
		return NULL;
	xa_for_each(&headers->records, handle, record) {
		if (record->deleted || strcmp(name, record->header.name))
			continue;
		if (index)
			*index = handle;
		return record;
	}
	return NULL;
}

const struct ipa_ipacm_header *ipa_ipacm_header_find(struct ipa *ipa, const char *name)
{
	struct ipa_ipacm_hdr_record *record = ipa_ipacm_header_named(ipa->ipacm_headers, name, NULL);

	return record && !record->wlan_template ? &record->header : NULL;
}

int ipa_ipacm_header_pin(struct ipa *ipa, u32 handle, u16 *word)
{
	struct ipa_ipacm_headers *headers = ipa->ipacm_headers;
	struct ipa_ipacm_hdr_record *record;

	*word = 0;
	if (!handle)
		return 0;
	if (!headers || headers->faulted)
		return -ENODEV;
	record = xa_load(&headers->records, handle);
	if (!record || !record->published || record->deleted)
		return -ENOENT;
	if (record->rule_references == U32_MAX)
		return -EOVERFLOW;

	record->rule_references++;
	*word = record->word;
	return 0;
}

const struct ipa_ipacm_header *ipa_ipacm_header_pin_data(struct ipa *ipa, u32 handle)
{
	struct ipa_ipacm_hdr_record *record;
	u16 word;
	int ret;

	if (!handle)
		return ERR_PTR(-EINVAL);
	ret = ipa_ipacm_header_pin(ipa, handle, &word);
	if (ret)
		return ERR_PTR(ret);
	record = xa_load(&ipa->ipacm_headers->records, handle);

	return &record->header;
}

void ipa_ipacm_header_unpin(struct ipa *ipa, u32 handle)
{
	struct ipa_ipacm_hdr_record *record;

	if (!handle)
		return;
	record = xa_load(&ipa->ipacm_headers->records, handle);
	record->rule_references--;
}

static bool ipa_ipacm_header_live(const struct ipa_ipacm_hdr_record *record)
{
	return !record->deleted || record->references || record->rule_references;
}

static int ipa_ipacm_header_publish(struct ipa *ipa)
{
	struct ipa_ipacm_headers *headers = ipa->ipacm_headers;
	struct ipa_ipacm_hdr_record *record;
	struct gsi_trans *trans;
	unsigned long handle;
	unsigned int bank;
	void *next;
	int ret;

	if (!headers)
		return 0;
	if (headers->faulted)
		return -EIO;
	if (!headers->banks) {
		headers->banks = dma_alloc_coherent(ipa->dev, 2 * IPA_IPACM_HDR_BANK_SIZE,
						    &headers->dma, GFP_KERNEL);
		if (!headers->banks)
			return -ENOMEM;
	}

	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret < 0)
		return ret;
	trans = ipa_cmd_trans_alloc(ipa, 3);
	if (!trans) {
		pm_runtime_mark_last_busy(ipa->dev);
		pm_runtime_put_autosuspend(ipa->dev);
		return -EBUSY;
	}

	bank = (headers->active ^ 1) * IPA_IPACM_HDR_BANK_SIZE;
	next = headers->banks + bank;
	memset(next, 0, IPA_IPACM_HDR_BANK_SIZE);
	xa_for_each(&headers->records, handle, record)
		if (ipa_ipacm_header_live(record))
			memcpy(next + record->word * sizeof(u32), record->header.data,
			       record->header.length);
	dma_wmb();

	/* Drain accesses to either bank before it can be reused. */
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ipa_cmd_hdr_init_system_add(trans, headers->dma + bank);
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	ret = gsi_trans_commit_wait(trans);
	pm_runtime_mark_last_busy(ipa->dev);
	pm_runtime_put_autosuspend(ipa->dev);
	if (ret) {
		/* A cancelled transaction leaves both bank addresses potentially live. */
		headers->faulted = true;
		return ret;
	}

	headers->active ^= 1;
	headers->active_valid = true;
	xa_for_each(&headers->records, handle, record) {
		if (ipa_ipacm_header_live(record))
			record->published = true;
		else
			ipa_ipacm_header_erase(headers, handle);
	}
	return 0;
}

int ipa_ipacm_header_enable(struct ipa *ipa)
{
	struct ipa_ipacm_headers *headers;
	int ret;

	ret = ipa_ipacm_header_init(ipa);
	if (ret)
		return ret;
	headers = ipa->ipacm_headers;
	if (headers->faulted)
		return -EIO;

	return headers->active_valid ? 0 : ipa_ipacm_header_publish(ipa);
}

static int ipa_ipacm_header_insert(struct ipa_ipacm_headers *headers,
				  struct ipa_ipacm_header_add *add)
{
	struct ipa_ipacm_hdr_record *record;
	unsigned int word, count;
	int ret;

	if (!add->name[0] || !memchr(add->name, '\0', sizeof(add->name)) ||
	    !add->length || add->length > IPA_IPACM_HDR_MAX_LEN ||
	    add->type >= IPA_IPACM_HDR_L2_TYPES || add->partial > 1 || add->eth_offset_valid > 1)
		return -EINVAL;
	if (add->eth_offset_valid && (add->length < ETH_ALEN ||
				      add->eth_offset > add->length - ETH_ALEN))
		return -EINVAL;
	if (ipa_ipacm_header_named(headers, add->name, NULL))
		return -EEXIST;

	count = DIV_ROUND_UP(add->length, sizeof(u32));
	word = bitmap_find_next_zero_area(headers->words, IPA_IPACM_HDR_WORDS, 0, count, 0);
	if (word + count > IPA_IPACM_HDR_WORDS)
		return -ENOSPC;
	record = kzalloc_obj(*record);
	if (!record)
		return -ENOMEM;
	strscpy(record->header.name, add->name);
	memcpy(record->header.data, add->data, add->length);
	record->header.length = add->length;
	record->header.type = add->type;
	record->header.partial = add->partial;
	record->header.eth_offset_valid = add->eth_offset_valid;
	record->header.eth_offset = add->eth_offset;
	record->word = word;
	ret = xa_alloc_cyclic(&headers->records, &add->handle, record, XA_LIMIT(1, U32_MAX),
			      &headers->next_handle, GFP_KERNEL);
	if (ret < 0) {
		kfree(record);
		return ret;
	}
	bitmap_set(headers->words, word, count);
	return 0;
}

static int ipa_ipacm_add_headers(struct ipa *ipa, void __user *arg)
{
	struct ipa_ipacm_header_add *entries __free(kfree) = NULL;
	struct ipa_ipacm_header_batch batch;
	unsigned int i;
	size_t size;
	int ret;

	if (copy_from_user(&batch, arg, sizeof(batch)))
		return -EFAULT;
	if (!batch.count || batch.commit > 1)
		return -EINVAL;
	ret = ipa_ipacm_header_init(ipa);
	if (ret)
		return ret;
	if (ipa->ipacm_headers->faulted)
		return -EIO;

	arg += sizeof(batch);
	size = array_size(batch.count, sizeof(*entries));
	entries = memdup_user(arg, size);
	if (IS_ERR(entries))
		return PTR_ERR(no_free_ptr(entries));
	for (i = 0; i < batch.count; i++) {
		entries[i].handle = 0;
		entries[i].status = ipa_ipacm_header_insert(ipa->ipacm_headers, &entries[i]) ? -1 : 0;
	}
	if (copy_to_user(arg, entries, size))
		ret = -EFAULT;
	else if (batch.commit)
		ret = ipa_ipacm_header_publish(ipa);
	if (ret)
		for (i = 0; i < batch.count; i++)
			if (!entries[i].status)
				ipa_ipacm_header_erase(ipa->ipacm_headers, entries[i].handle);
	return ret;
}

static int ipa_ipacm_del_headers(struct ipa *ipa, void __user *arg)
{
	struct ipa_ipacm_header_delete *entries __free(kfree) = NULL;
	struct ipa_ipacm_header_batch batch;
	struct ipa_ipacm_headers *headers = ipa->ipacm_headers;
	struct ipa_ipacm_hdr_record *record;
	unsigned int i;
	size_t size;
	int ret = 0;

	if (copy_from_user(&batch, arg, sizeof(batch)))
		return -EFAULT;
	if (!batch.count || batch.commit > 1)
		return -EINVAL;
	if (headers && headers->faulted)
		return -EIO;

	arg += sizeof(batch);
	size = array_size(batch.count, sizeof(*entries));
	entries = memdup_user(arg, size);
	if (IS_ERR(entries))
		return PTR_ERR(no_free_ptr(entries));
	for (i = 0; i < batch.count; i++) {
		record = headers ? xa_load(&headers->records, entries[i].handle) : NULL;
		if (!record || record->deleted) {
			entries[i].status = -1;
			continue;
		}
		record->deleted = true;
		entries[i].status = 0;
	}
	if (copy_to_user(arg, entries, size))
		ret = -EFAULT;
	else if (batch.commit)
		ret = ipa_ipacm_header_publish(ipa);
	if (ret)
		for (i = 0; i < batch.count; i++)
			if (!entries[i].status) {
				record = xa_load(&headers->records, entries[i].handle);
				record->deleted = false;
			}
	return ret;
}

static int ipa_ipacm_header_import(struct ipa *ipa, struct ipa_ipacm_header_handle *query,
				   const struct ipa_ipacm_header *wlan)
{
	struct ipa_ipacm_hdr_record *record;
	struct ipa_ipacm_header rmnet = {};
	const struct ipa_ipacm_header *header = wlan;
	struct ipa_ipacm_header_add add = {};
	int ret;

	if (!header) {
		ret = ipa_ipacm_rmnet_header(ipa, query->name, &rmnet);
		if (ret)
			return ret;
		header = &rmnet;
	}
	ret = ipa_ipacm_header_init(ipa);
	if (ret)
		return ret;
	if (ipa->ipacm_headers->faulted)
		return -EIO;
	strscpy(add.name, header->name);
	memcpy(add.data, header->data, header->length);
	add.length = header->length;
	add.type = header->type;
	add.partial = header->partial;
	add.eth_offset_valid = header->eth_offset_valid;
	add.eth_offset = header->eth_offset;
	ret = ipa_ipacm_header_insert(ipa->ipacm_headers, &add);
	if (ret)
		return ret;
	record = xa_load(&ipa->ipacm_headers->records, add.handle);
	record->wlan_template = !!wlan;
	ret = ipa_ipacm_header_publish(ipa);
	if (ret) {
		ipa_ipacm_header_erase(ipa->ipacm_headers, add.handle);
		return ret;
	}
	query->handle = add.handle;
	return 0;
}

static int ipa_ipacm_get_header(struct ipa *ipa, void __user *arg)
{
	struct ipa_ipacm_header_handle query = {};
	struct ipa_ipacm_hdr_record *record;
	const struct ipa_ipacm_header *wlan;
	int ret;

	if (copy_from_user(query.name, arg, sizeof(query.name)))
		return -EFAULT;
	if (!memchr(query.name, '\0', sizeof(query.name)))
		return -EINVAL;
	record = ipa_ipacm_header_named(ipa->ipacm_headers, query.name, &query.handle);
	wlan = ipa_ipacm_wlan_header(ipa, query.name);
	if (record && record->wlan_template) {
		if (!wlan)
			return -ENOENT;
		if (memcmp(wlan, &record->header, sizeof(*wlan))) {
			record->deleted = true;
			record = NULL;
		}
	}
	if (!record) {
		ret = ipa_ipacm_header_import(ipa, &query, wlan);
		if (ret)
			return ret;
		record = xa_load(&ipa->ipacm_headers->records, query.handle);
	}
	if (record->references == U32_MAX)
		return -EOVERFLOW;
	if (copy_to_user(arg, &query, sizeof(query)))
		return -EFAULT;
	record->references++;
	return 0;
}

int ipa_ipacm_header_cleanup(struct ipa *ipa)
{
	struct ipa_ipacm_headers *headers = ipa->ipacm_headers;
	struct ipa_ipacm_hdr_record *record;
	unsigned long handle;
	int ret;

	ipa_ipacm_proc_reset(ipa);
	if (headers) {
		xa_for_each(&headers->records, handle, record) {
			record->deleted = true;
			record->references = 0;
		}
	}
	ret = ipa_ipacm_header_publish(ipa);
	if (ret)
		return ret;
	return ipa_ipacm_proc_publish(ipa);
}

long ipa_ipacm_header_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			    void __user *argp, unsigned int ptr_size)
{
	struct ipa_ipacm_headers *headers = ipa->ipacm_headers;
	struct ipa_ipacm_hdr_record *record;
	unsigned long handle;
	int ret;

	switch (cmd) {
	case IPA_IPACM_COMMIT_HEADER:
		ret = ipa_ipacm_header_publish(ipa);
		return ret ?: ipa_ipacm_proc_publish(ipa);
	case IPA_IPACM_RESET_HEADER:
		ipa_ipacm_proc_reset(ipa);
		if (headers)
			xa_for_each(&headers->records, handle, record)
				record->deleted = true;
		return 0;
	case IPA_IPACM_PUT_HEADER:
		if (!headers || arg > U32_MAX)
			return -EINVAL;
		record = xa_load(&headers->records, arg);
		if (!record || !record->references)
			return -ENOENT;
		record->references--;
		return 0;
	}
	if (_IOC_DIR(cmd) != (_IOC_READ | _IOC_WRITE) || _IOC_SIZE(cmd) != ptr_size)
		return -ENOIOCTLCMD;
	switch (_IOC_NR(cmd)) {
	case IPA_IPACM_ADD_HEADER:
		return ipa_ipacm_add_headers(ipa, argp);
	case IPA_IPACM_DEL_HEADER:
		return ipa_ipacm_del_headers(ipa, argp);
	case IPA_IPACM_GET_HEADER:
		return ipa_ipacm_get_header(ipa, argp);
	case IPA_IPACM_ADD_PROC_CTX:
	case IPA_IPACM_DEL_PROC_CTX:
		return ipa_ipacm_proc_batch(ipa, argp, _IOC_NR(cmd) == IPA_IPACM_ADD_PROC_CTX);
	default:
		return -ENOIOCTLCMD;
	}
}
