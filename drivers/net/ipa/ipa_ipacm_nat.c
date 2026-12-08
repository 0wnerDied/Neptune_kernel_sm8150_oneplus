// SPDX-License-Identifier: GPL-2.0-only
/* IPv4 NAT and IPv6CT ABI and wire formats from the CLO msm-4.14 IPA driver. */

#include <linux/cleanup.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/kref.h>
#include <linux/log2.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/shmem_fs.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/qcom-ipa-ipacm-nat.h>

#include "gsi_trans.h"
#include "ipa.h"
#include "ipa_cmd.h"
#include "ipa_ipacm_nat.h"
#include "ipa_mem.h"

#define IPA_NAT_RULE_BYTES	32
#define IPA_NAT_INDEX_BYTES	4
#define IPA_IPV6CT_RULE_BYTES	64
#define IPA_NAT_EMPTY_BYTES	128
#define IPA_NAT_QMAP_TETH_BIT	BIT(30)
#define IPA_NAT_DMA_OPS_MAX	4

static_assert(sizeof(struct ipa_ipacm_nat_alloc) == 48);
static_assert(sizeof(struct ipa_ipacm_nat_alloc32) == 40);
static_assert(offsetof(struct ipa_ipacm_nat_alloc, offset) == 40);
static_assert(sizeof(struct ipa_ipacm_table_alloc) == 16);
static_assert(sizeof(struct ipa_ipacm_table_alloc32) == 8);
static_assert(offsetof(struct ipa_ipacm_table_alloc, offset) == 8);
static_assert(sizeof(struct ipa_ipacm_nat_init) == 32);
static_assert(offsetof(struct ipa_ipacm_nat_init, public_ip) == 24);
static_assert(sizeof(struct ipa_ipacm_ipv6ct_init) == 16);
static_assert(offsetof(struct ipa_ipacm_ipv6ct_init, table_index) == 12);
static_assert(sizeof(struct ipa_ipacm_nat_delete) == 8);
static_assert(sizeof(struct ipa_ipacm_table_del) == 2);
static_assert(sizeof(struct ipa_ipacm_nat_dma_op) == 12);
static_assert(offsetof(struct ipa_ipacm_nat_dma_batch, ops) == 4);
static_assert(sizeof(struct ipa_ipacm_nat_pdn_entry) == 16);
static_assert(IPA_NAT_DMA_OPS_MAX < IPA_COMMAND_TRANS_TRE_MAX);

struct ipa_nat_pdn {
	__le32 public_ip;
	__le32 src_metadata;
	__le32 dst_metadata;
	__le32 reserved;
};

struct ipa_nat_range {
	u32 offset;
	u32 size;
};

enum ipa_nat_state {
	IPA_NAT_UNCONFIGURED,
	IPA_NAT_IDLE,
	IPA_NAT_ACTIVE,
	IPA_NAT_RESET_REQUIRED,
};

struct ipa_nat_buffer {
	struct mutex map_lock;
	struct file *file;
	struct sg_table sgt;
	void *virt;
	dma_addr_t dma;
	size_t size;
	bool mapped;
	bool revoked;
};

struct ipa_nat_table {
	struct ipa_ipacm_nat *nat;
	struct miscdevice misc;
	struct ipa_nat_buffer *buffer;
	const char *name;
	size_t max_size;
	enum ipa_nat_state state;
	bool registered;
};

struct ipa_ipacm_nat {
	struct ipa *ipa;
	struct kref ref;
	struct mutex lock;
	struct ipa_nat_table v4;
	struct ipa_nat_table v6ct;
	void *empty;
	dma_addr_t empty_dma;
	struct ipa_nat_pdn *pdn;
	dma_addr_t pdn_dma;
	const struct ipa_mem *pdn_mem;
	struct ipa_nat_range v4_ranges[IPA_NAT_TABLE_COUNT];
	struct ipa_nat_range v6ct_ranges[IPA_IPV6CT_TABLE_COUNT];
	bool online;
};

static int ipa_nat_pages_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static const struct file_operations ipa_nat_pages_fops = {
	.owner = THIS_MODULE,
	.release = ipa_nat_pages_release,
};

static struct ipa_nat_buffer *ipa_nat_buffer_alloc(struct device *dev, const char *name,
						   size_t size)
{
	const struct file_operations *fops;
	struct ipa_nat_buffer *buf;
	int ret;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	mutex_init(&buf->map_lock);
	buf->size = size;
	buf->virt = dma_alloc_coherent(dev, PAGE_ALIGN(size), &buf->dma, GFP_KERNEL);
	if (!buf->virt) {
		ret = -ENOMEM;
		goto free_buffer;
	}
	ret = dma_get_sgtable(dev, &buf->sgt, buf->virt, buf->dma, PAGE_ALIGN(size));
	if (ret)
		goto free_dma;

	/* Give each allocation a distinct address space for revoking its VMAs. */
	buf->file = shmem_kernel_file_setup(name, 0, EMPTY_VMA_FLAGS);
	if (IS_ERR(buf->file)) {
		ret = PTR_ERR(buf->file);
		goto free_sg;
	}
	fops = fops_get(&ipa_nat_pages_fops);
	if (!fops) {
		ret = -ENODEV;
		goto put_file;
	}
	replace_fops(buf->file, fops);
	buf->file->private_data = buf;
	return buf;

put_file:
	fput(buf->file);
free_sg:
	sg_free_table(&buf->sgt);
free_dma:
	dma_free_coherent(dev, PAGE_ALIGN(size), buf->virt, buf->dma);
free_buffer:
	kfree(buf);
	return ERR_PTR(ret);
}

static void ipa_nat_buffer_revoke(struct ipa_nat_buffer *buf)
{
	scoped_guard(mutex, &buf->map_lock) {
		if (buf->revoked)
			return;
		buf->revoked = true;
	}
	unmap_mapping_range(buf->file->f_mapping, 0, 0, 1);
}

static void ipa_nat_buffer_free(struct device *dev, struct ipa_nat_buffer *buf)
{
	ipa_nat_buffer_revoke(buf);
	sg_free_table(&buf->sgt);
	dma_free_coherent(dev, PAGE_ALIGN(buf->size), buf->virt, buf->dma);
	fput(buf->file);
}

static vm_fault_t ipa_nat_buffer_fault(struct vm_fault *vmf)
{
	struct ipa_nat_buffer *buf = vmf->vma->vm_file->private_data;
	struct sg_page_iter iter;
	pgoff_t index = 0;

	guard(mutex)(&buf->map_lock);
	if (buf->revoked || vmf->pgoff >= (PAGE_ALIGN(buf->size) >> PAGE_SHIFT))
		return VM_FAULT_SIGBUS;

	for_each_sgtable_page(&buf->sgt, &iter, 0) {
		if (index++ == vmf->pgoff)
			return vmf_insert_pfn(vmf->vma, vmf->address,
					      page_to_pfn(sg_page_iter_page(&iter)));
	}
	return VM_FAULT_SIGBUS;
}

static const struct vm_operations_struct ipa_nat_vm_ops = {
	.fault = ipa_nat_buffer_fault,
};

static int ipa_nat_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ipa_nat_table *tbl = file->private_data;
	struct ipa_ipacm_nat *nat = tbl->nat;
	struct ipa_nat_buffer *buf;

	guard(mutex)(&nat->lock);
	if (!nat->online)
		return -ENODEV;
	buf = tbl->buffer;
	if (!buf)
		return -ENXIO;
	if (vma->vm_pgoff || vma->vm_end - vma->vm_start != PAGE_ALIGN(buf->size) ||
	    !(vma->vm_flags & VM_SHARED) || (vma->vm_flags & VM_EXEC))
		return -EINVAL;

	vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vm_flags_clear(vma, VM_MAYEXEC);
	if (!dev_is_dma_coherent(nat->ipa->dev))
		vma->vm_page_prot = pgprot_dmacoherent(vma->vm_page_prot);
	vma_set_file(vma, buf->file);
	vma->vm_ops = &ipa_nat_vm_ops;
	buf->mapped = true;
	return 0;
}

static void ipa_nat_free(struct kref *ref)
{
	struct ipa_ipacm_nat *nat = container_of(ref, struct ipa_ipacm_nat, ref);

	kfree(nat);
}

static int ipa_nat_open(struct inode *inode, struct file *file)
{
	struct ipa_nat_table *tbl = container_of(file->private_data, struct ipa_nat_table, misc);
	struct ipa_ipacm_nat *nat = tbl->nat;
	int ret;

	guard(mutex)(&nat->lock);
	if (!nat->online)
		return -ENODEV;
	ret = nonseekable_open(inode, file);
	if (ret)
		return ret;
	kref_get(&nat->ref);
	file->private_data = tbl;
	return 0;
}

static int ipa_nat_release(struct inode *inode, struct file *file)
{
	struct ipa_nat_table *tbl = file->private_data;

	kref_put(&tbl->nat->ref, ipa_nat_free);
	return 0;
}

static const struct file_operations ipa_nat_fops = {
	.owner = THIS_MODULE,
	.open = ipa_nat_open,
	.release = ipa_nat_release,
	.mmap = ipa_nat_mmap,
};

static struct gsi_trans *ipa_nat_trans_alloc(struct ipa_ipacm_nat *nat, u32 count)
{
	struct ipa *ipa = nat->ipa;
	struct gsi_trans *trans;
	int ret;

	lockdep_assert_held(&nat->lock);
	if (!READ_ONCE(ipa->setup_complete))
		return ERR_PTR(-ENODEV);
	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret < 0)
		return ERR_PTR(ret);
	trans = ipa_cmd_trans_alloc(ipa, count);
	if (!trans) {
		pm_runtime_mark_last_busy(ipa->dev);
		pm_runtime_put_autosuspend(ipa->dev);
		return ERR_PTR(-EBUSY);
	}
	return trans;
}

static int ipa_nat_commit(struct ipa_ipacm_nat *nat, struct gsi_trans *trans,
			  struct ipa_nat_table *tbl)
{
	int ret = gsi_trans_commit_wait(trans);

	pm_runtime_mark_last_busy(nat->ipa->dev);
	pm_runtime_put_autosuspend(nat->ipa->dev);
	if (ret && tbl)
		WRITE_ONCE(tbl->state, IPA_NAT_RESET_REQUIRED);
	return ret;
}

static int ipa_nat_program(struct ipa_ipacm_nat *nat, const struct ipa_ipv4_nat_config *config,
			   u32 public_ip)
{
	struct gsi_trans *trans;

	trans = ipa_nat_trans_alloc(nat, 4);
	if (IS_ERR(trans))
		return PTR_ERR(trans);

	memset(nat->pdn, 0, nat->pdn_mem->size);
	nat->pdn[0].public_ip = cpu_to_le32(public_ip);
	dma_wmb();
	ipa_cmd_register_write_add(trans, 0, 0, 0, false);
	ipa_cmd_ipv4_nat_init_add(trans, config);
	ipa_cmd_dma_shared_mem_add(trans, nat->pdn_mem->offset, nat->pdn_mem->size,
				   nat->pdn_dma, true);
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	return ipa_nat_commit(nat, trans, &nat->v4);
}

static int ipa_nat_program_empty(struct ipa_ipacm_nat *nat)
{
	struct ipa_ipv4_nat_config config = {};
	unsigned int i;
	int ret;

	lockdep_assert_held(&nat->lock);
	/* The zero-sized tables keep valid DMA addresses even on a miss. */
	for (i = 0; i < ARRAY_SIZE(config.table); i++)
		config.table[i] = nat->empty_dma;
	ret = ipa_nat_program(nat, &config, 0);
	if (!ret)
		WRITE_ONCE(nat->v4.state, IPA_NAT_IDLE);

	return ret;
}

static int ipa_ipv6ct_program(struct ipa_ipacm_nat *nat, const struct ipa_ipv6ct_config *config)
{
	struct gsi_trans *trans;

	trans = ipa_nat_trans_alloc(nat, 3);
	if (IS_ERR(trans))
		return PTR_ERR(trans);

	dma_wmb();
	ipa_cmd_register_write_add(trans, 0, 0, 0, false);
	ipa_cmd_ipv6ct_init_add(trans, config);
	ipa_cmd_register_write_add(trans, 0, 0, 0, true);
	return ipa_nat_commit(nat, trans, &nat->v6ct);
}

static int ipa_ipv6ct_program_empty(struct ipa_ipacm_nat *nat)
{
	struct ipa_ipv6ct_config config = {};
	unsigned int i;
	int ret;

	lockdep_assert_held(&nat->lock);
	/* The zero-sized tables keep valid DMA addresses even on a miss. */
	for (i = 0; i < ARRAY_SIZE(config.table); i++)
		config.table[i] = nat->empty_dma;
	ret = ipa_ipv6ct_program(nat, &config);
	if (!ret)
		WRITE_ONCE(nat->v6ct.state, IPA_NAT_IDLE);

	return ret;
}

static int ipa_nat_alloc_buffer(struct ipa_ipacm_nat *nat, struct ipa_nat_table *tbl, u64 size)
{
	struct ipa_nat_buffer *buf;

	if (!size || size > tbl->max_size)
		return -EINVAL;
	if (tbl->buffer)
		return -EBUSY;

	buf = ipa_nat_buffer_alloc(nat->ipa->dev, tbl->name, size);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	tbl->buffer = buf;
	return 0;
}

static int ipa_nat_alloc_legacy(struct ipa_ipacm_nat *nat, void __user *arg, unsigned int ptr_size)
{
	struct ipa_ipacm_nat_alloc32 __user *req32 = arg;
	struct ipa_ipacm_nat_alloc __user *req = arg;
	u64 size;
	int ret;

	if (ptr_size == sizeof(u32)) {
		u32 size32;

		if (get_user(size32, &req32->size))
			return -EFAULT;
		size = size32;
	} else if (get_user(size, &req->size)) {
		return -EFAULT;
	}
	ret = ipa_nat_alloc_buffer(nat, &nat->v4, size);
	if (ret)
		return ret;
	ret = ptr_size == sizeof(u32) ? put_user(0, &req32->offset) : put_user(0, &req->offset);
	if (ret) {
		ipa_nat_buffer_free(nat->ipa->dev, nat->v4.buffer);
		nat->v4.buffer = NULL;
	}
	return ret;
}

static int ipa_nat_alloc_table(struct ipa_ipacm_nat *nat, struct ipa_nat_table *tbl,
			       void __user *arg, unsigned int ptr_size)
{
	struct ipa_ipacm_table_alloc32 __user *req32 = arg;
	struct ipa_ipacm_table_alloc __user *req = arg;
	u64 size;
	int ret;

	if (ptr_size == sizeof(u32)) {
		u32 size32;

		if (get_user(size32, &req32->size))
			return -EFAULT;
		size = size32;
	} else if (get_user(size, &req->size)) {
		return -EFAULT;
	}
	ret = ipa_nat_alloc_buffer(nat, tbl, size);
	if (ret)
		return ret;
	ret = ptr_size == sizeof(u32) ? put_user(0, &req32->offset) : put_user(0, &req->offset);
	if (ret) {
		ipa_nat_buffer_free(nat->ipa->dev, tbl->buffer);
		tbl->buffer = NULL;
	}
	return ret;
}

static bool ipa_nat_ranges_valid(const struct ipa_nat_range *ranges, unsigned int count,
				 size_t size)
{
	unsigned int i, j;

	for (i = 0; i < count; i++) {
		const struct ipa_nat_range *a = &ranges[i];

		if (!IS_ALIGNED(a->offset, IPA_NAT_INDEX_BYTES) ||
		    a->offset > size || a->size > size - a->offset)
			return false;
		for (j = 0; j < i; j++) {
			const struct ipa_nat_range *b = &ranges[j];

			if (a->size && b->size && a->offset < b->offset + b->size &&
			    b->offset < a->offset + a->size)
				return false;
		}
	}
	return true;
}

static int ipa_nat_init_table(struct ipa_ipacm_nat *nat, void __user *arg)
{
	struct ipa_ipacm_nat_init req;
	struct ipa_ipv4_nat_config config;
	struct ipa_nat_range ranges[IPA_NAT_TABLE_COUNT];
	struct ipa_nat_buffer *buf = nat->v4.buffer;
	u32 base_count;
	unsigned int i;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!buf || !buf->mapped)
		return -ENXIO;
	if (nat->v4.state != IPA_NAT_IDLE && nat->v4.state != IPA_NAT_UNCONFIGURED)
		return -EBUSY;

	base_count = (u32)req.base_entries + 1;
	if (req.table_index || req.mem_type || req.focus_change ||
	    !req.base_entries || req.base_entries > IPA_NAT_BASE_ENTRIES_MAX ||
	    req.expansion_entries > IPA_NAT_EXPANSION_ENTRIES_MAX ||
	    !is_power_of_2(base_count))
		return -EINVAL;

	ranges[IPA_NAT_RULES] = (struct ipa_nat_range) {
		req.rules_offset, base_count * IPA_NAT_RULE_BYTES,
	};
	ranges[IPA_NAT_RULES_EXPANSION] = (struct ipa_nat_range) {
		req.rules_expansion_offset, req.expansion_entries * IPA_NAT_RULE_BYTES,
	};
	ranges[IPA_NAT_INDEX] = (struct ipa_nat_range) {
		req.index_offset, base_count * IPA_NAT_INDEX_BYTES,
	};
	ranges[IPA_NAT_INDEX_EXPANSION] = (struct ipa_nat_range) {
		req.index_expansion_offset, req.expansion_entries * IPA_NAT_INDEX_BYTES,
	};
	if (!ipa_nat_ranges_valid(ranges, ARRAY_SIZE(ranges), buf->size))
		return -EINVAL;

	for (i = 0; i < IPA_NAT_TABLE_COUNT; i++)
		config.table[i] = ranges[i].size ? buf->dma + ranges[i].offset : nat->empty_dma;
	config.base_entries = req.base_entries;
	config.expansion_entries = req.expansion_entries;
	config.pdn_offset = nat->pdn_mem->offset;
	ret = ipa_nat_program(nat, &config, req.public_ip);
	if (ret)
		return ret;

	memcpy(nat->v4_ranges, ranges, sizeof(ranges));
	WRITE_ONCE(nat->v4.state, IPA_NAT_ACTIVE);
	return 0;
}

static int ipa_ipv6ct_init_table(struct ipa_ipacm_nat *nat, void __user *arg)
{
	struct ipa_ipacm_ipv6ct_init req;
	struct ipa_ipv6ct_config config;
	struct ipa_nat_range ranges[IPA_IPV6CT_TABLE_COUNT];
	struct ipa_nat_buffer *buf = nat->v6ct.buffer;
	u32 base_count;
	unsigned int i;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!buf || !buf->mapped)
		return -ENXIO;
	if (nat->v6ct.state != IPA_NAT_IDLE && nat->v6ct.state != IPA_NAT_UNCONFIGURED)
		return -EBUSY;

	base_count = (u32)req.table_entries + 1;
	if (req.table_index || !req.table_entries ||
	    req.table_entries > IPA_NAT_BASE_ENTRIES_MAX ||
	    req.expn_table_entries > IPA_NAT_EXPANSION_ENTRIES_MAX ||
	    !is_power_of_2(base_count))
		return -EINVAL;

	ranges[IPA_IPV6CT_RULES] = (struct ipa_nat_range) {
		req.base_table_offset, base_count * IPA_IPV6CT_RULE_BYTES,
	};
	ranges[IPA_IPV6CT_RULES_EXPANSION] = (struct ipa_nat_range) {
		req.expn_table_offset, req.expn_table_entries * IPA_IPV6CT_RULE_BYTES,
	};
	if (!ipa_nat_ranges_valid(ranges, ARRAY_SIZE(ranges), buf->size))
		return -EINVAL;

	for (i = 0; i < IPA_IPV6CT_TABLE_COUNT; i++)
		config.table[i] = ranges[i].size ? buf->dma + ranges[i].offset : nat->empty_dma;
	config.base_entries = req.table_entries;
	config.expansion_entries = req.expn_table_entries;
	ret = ipa_ipv6ct_program(nat, &config);
	if (ret)
		return ret;

	memcpy(nat->v6ct_ranges, ranges, sizeof(ranges));
	WRITE_ONCE(nat->v6ct.state, IPA_NAT_ACTIVE);
	return 0;
}

static int ipa_nat_table_dma(struct ipa_ipacm_nat *nat, void __user *arg)
{
	struct ipa_ipacm_nat_dma_batch __user *batch = arg;
	struct ipa_ipacm_nat_dma_op ops[IPA_NAT_DMA_OPS_MAX];
	struct gsi_trans *trans;
	bool touch_v4 = false;
	bool touch_v6ct = false;
	unsigned int i;
	u8 count;
	int ret;

	if (get_user(count, &batch->count))
		return -EFAULT;
	/* MSM8150 uses DDR for every update, including old uninitialized mem_type. */
	if (!count || count > ARRAY_SIZE(ops))
		return -EINVAL;
	if (copy_from_user(ops, batch->ops, count * sizeof(*ops)))
		return -EFAULT;

	for (i = 0; i < count; i++) {
		const struct ipa_ipacm_nat_dma_op *op = &ops[i];
		u32 size;

		if (op->table_index || !IS_ALIGNED(op->offset, sizeof(op->data)))
			return -EINVAL;
		if (op->base_addr < IPA_NAT_TABLE_COUNT) {
			if (nat->v4.state != IPA_NAT_ACTIVE)
				return -ENXIO;
			size = nat->v4_ranges[op->base_addr].size;
			touch_v4 = true;
		} else if (op->base_addr < IPA_TABLE_DMA_COUNT) {
			if (nat->v6ct.state != IPA_NAT_ACTIVE)
				return -ENXIO;
			size = nat->v6ct_ranges[op->base_addr - IPA_TABLE_DMA_IPV6CT_RULES].size;
			touch_v6ct = true;
		} else {
			return -EINVAL;
		}
		if (size < sizeof(op->data) || op->offset > size - sizeof(op->data))
			return -EINVAL;
	}

	trans = ipa_nat_trans_alloc(nat, count + 1);
	if (IS_ERR(trans))
		return PTR_ERR(trans);
	dma_wmb();
	ipa_cmd_register_write_add(trans, 0, 0, 0, false);
	for (i = 0; i < count; i++)
		ipa_cmd_nat_table_dma_add(trans, ops[i].base_addr, ops[i].offset, ops[i].data);
	ret = ipa_nat_commit(nat, trans, NULL);
	if (ret) {
		if (touch_v4)
			WRITE_ONCE(nat->v4.state, IPA_NAT_RESET_REQUIRED);
		if (touch_v6ct)
			WRITE_ONCE(nat->v6ct.state, IPA_NAT_RESET_REQUIRED);
	}
	return ret;
}

static int ipa_nat_modify_pdn(struct ipa_ipacm_nat *nat, void __user *arg)
{
	struct ipa_ipacm_nat_pdn_entry req;
	struct gsi_trans *trans;
	u32 offset;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (nat->v4.state != IPA_NAT_ACTIVE)
		return -ENXIO;
	if (req.pdn_index >= IPA_IPACM_NAT_PDN_COUNT)
		return -EINVAL;

	trans = ipa_nat_trans_alloc(nat, 1);
	if (IS_ERR(trans))
		return PTR_ERR(trans);
	nat->pdn[req.pdn_index] = (struct ipa_nat_pdn) {
		.public_ip = cpu_to_le32(req.public_ip),
		.src_metadata = cpu_to_le32(req.src_metadata | IPA_NAT_QMAP_TETH_BIT),
		.dst_metadata = cpu_to_le32(req.dst_metadata),
	};
	offset = req.pdn_index * sizeof(*nat->pdn);
	dma_wmb();
	ipa_cmd_dma_shared_mem_add(trans, nat->pdn_mem->offset + offset, sizeof(*nat->pdn),
				   nat->pdn_dma + offset, true);
	return ipa_nat_commit(nat, trans, &nat->v4);
}

static int ipa_nat_v4_reset_locked(struct ipa_ipacm_nat *nat)
{
	int ret;

	lockdep_assert_held(&nat->lock);
	if (nat->v4.state == IPA_NAT_ACTIVE || nat->v4.state == IPA_NAT_RESET_REQUIRED) {
		ret = ipa_nat_program_empty(nat);
		if (ret)
			return ret;
	}
	if (nat->v4.buffer) {
		ipa_nat_buffer_free(nat->ipa->dev, nat->v4.buffer);
		nat->v4.buffer = NULL;
	}
	return 0;
}

static int ipa_ipv6ct_reset_locked(struct ipa_ipacm_nat *nat)
{
	int ret;

	lockdep_assert_held(&nat->lock);
	if (nat->v6ct.state == IPA_NAT_ACTIVE || nat->v6ct.state == IPA_NAT_RESET_REQUIRED) {
		ret = ipa_ipv6ct_program_empty(nat);
		if (ret)
			return ret;
	}
	if (nat->v6ct.buffer) {
		ipa_nat_buffer_free(nat->ipa->dev, nat->v6ct.buffer);
		nat->v6ct.buffer = NULL;
	}
	return 0;
}

int ipa_ipacm_nat_reset(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;
	int ret_v4, ret_v6;

	if (!nat)
		return 0;
	guard(mutex)(&nat->lock);
	ret_v4 = ipa_nat_v4_reset_locked(nat);
	ret_v6 = ipa_ipv6ct_reset_locked(nat);
	return ret_v4 ?: ret_v6;
}

int ipa_ipacm_nat_prepare(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;

	if (!nat)
		return -ENODEV;
	guard(mutex)(&nat->lock);
	if (!nat->online)
		return -ENODEV;
	if (nat->v4.state == IPA_NAT_RESET_REQUIRED)
		return -EIO;

	return nat->v4.state == IPA_NAT_UNCONFIGURED ? ipa_nat_program_empty(nat) : 0;
}

bool ipa_ipacm_nat_ready(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;

	return nat && READ_ONCE(nat->online) && READ_ONCE(nat->v4.state) == IPA_NAT_ACTIVE;
}

int ipa_ipacm_ipv6ct_prepare(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;

	if (!nat)
		return -ENODEV;
	guard(mutex)(&nat->lock);
	if (!nat->online)
		return -ENODEV;
	if (nat->v6ct.state == IPA_NAT_RESET_REQUIRED)
		return -EIO;

	return nat->v6ct.state == IPA_NAT_UNCONFIGURED ? ipa_ipv6ct_program_empty(nat) : 0;
}

bool ipa_ipacm_ipv6ct_ready(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;

	return nat && READ_ONCE(nat->online) && READ_ONCE(nat->v6ct.state) == IPA_NAT_ACTIVE;
}

long ipa_ipacm_nat_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			 void __user *argp, unsigned int ptr_size)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;
	unsigned int nr = _IOC_NR(cmd);
	struct ipa_ipacm_nat_delete del;
	struct ipa_ipacm_table_del tdel;

	if (_IOC_TYPE(cmd) != IPA_IPACM_IOCTL_MAGIC ||
	    _IOC_DIR(cmd) != (_IOC_READ | _IOC_WRITE) || _IOC_SIZE(cmd) != ptr_size)
		return -ENOIOCTLCMD;
	if (!nat)
		return -ENOIOCTLCMD;

	guard(mutex)(&nat->lock);
	if (!nat->online)
		return -ENOIOCTLCMD;
	switch (nr) {
	case IPA_IPACM_NAT_ALLOC:
		return ipa_nat_alloc_legacy(nat, argp, ptr_size);
	case IPA_IPACM_NAT_ALLOC_TABLE:
		return ipa_nat_alloc_table(nat, &nat->v4, argp, ptr_size);
	case IPA_IPACM_IPV6CT_ALLOC_TABLE:
		return ipa_nat_alloc_table(nat, &nat->v6ct, argp, ptr_size);
	case IPA_IPACM_NAT_INIT:
		return ipa_nat_init_table(nat, argp);
	case IPA_IPACM_IPV6CT_INIT:
		return ipa_ipv6ct_init_table(nat, argp);
	case IPA_IPACM_NAT_DMA:
		return ipa_nat_table_dma(nat, argp);
	case IPA_IPACM_NAT_DELETE:
		if (copy_from_user(&del, argp, sizeof(del)))
			return -EFAULT;
		if (del.table_index)
			return -EINVAL;
		return ipa_nat_v4_reset_locked(nat);
	case IPA_IPACM_NAT_DEL_TABLE:
		if (copy_from_user(&tdel, argp, sizeof(tdel)))
			return -EFAULT;
		if (tdel.table_index)
			return -EINVAL;
		return ipa_nat_v4_reset_locked(nat);
	case IPA_IPACM_IPV6CT_DEL_TABLE:
		if (copy_from_user(&tdel, argp, sizeof(tdel)))
			return -EFAULT;
		if (tdel.table_index)
			return -EINVAL;
		return ipa_ipv6ct_reset_locked(nat);
	case IPA_IPACM_NAT_GET_OFFSET:
		return nat->v4.buffer ? put_user(0, (u32 __user *)argp) : -ENXIO;
	case IPA_IPACM_NAT_MODIFY_PDN:
		return ipa_nat_modify_pdn(nat, argp);
	}
	return -ENOIOCTLCMD;
}

int ipa_ipacm_nat_start(struct ipa *ipa)
{
	const struct ipa_mem *mem = ipa_mem_find(ipa, IPA_MEM_PDN_CONFIG);
	struct ipa_ipacm_nat *nat;
	int ret;

	if (ipa->version != IPA_VERSION_4_1 || !mem ||
	    mem->size != IPA_IPACM_NAT_PDN_COUNT * sizeof(*nat->pdn))
		return -ENODEV;
	nat = kzalloc_obj(*nat);
	if (!nat)
		return -ENOMEM;
	nat->ipa = ipa;
	nat->pdn_mem = mem;
	nat->pdn = dma_alloc_coherent(ipa->dev, mem->size, &nat->pdn_dma, GFP_KERNEL);
	if (!nat->pdn) {
		kfree(nat);
		return -ENOMEM;
	}
	nat->empty = dma_alloc_coherent(ipa->dev, IPA_NAT_EMPTY_BYTES, &nat->empty_dma, GFP_KERNEL);
	if (!nat->empty) {
		ret = -ENOMEM;
		goto free_pdn;
	}

	kref_init(&nat->ref);
	mutex_init(&nat->lock);
	nat->v4 = (struct ipa_nat_table) {
		.nat = nat,
		.name = "ipaNatTable",
		.max_size = SZ_256K,
		.misc = {
			.minor = MISC_DYNAMIC_MINOR,
			.name = "ipaNatTable",
			.fops = &ipa_nat_fops,
			.parent = ipa->dev,
			.mode = 0660,
		},
	};
	nat->v6ct = (struct ipa_nat_table) {
		.nat = nat,
		.name = "ipaIpv6CTTable",
		.max_size = SZ_512K,
		.misc = {
			.minor = MISC_DYNAMIC_MINOR,
			.name = "ipaIpv6CTTable",
			.fops = &ipa_nat_fops,
			.parent = ipa->dev,
			.mode = 0600,
		},
	};
	WRITE_ONCE(nat->online, true);
	ret = misc_register(&nat->v4.misc);
	if (ret)
		goto free_empty;
	nat->v4.registered = true;

	ret = misc_register(&nat->v6ct.misc);
	if (ret)
		goto deregister_v4;
	nat->v6ct.registered = true;

	ipa->ipacm_nat = nat;
	return 0;

deregister_v4:
	misc_deregister(&nat->v4.misc);
	nat->v4.registered = false;
free_empty:
	dma_free_coherent(ipa->dev, IPA_NAT_EMPTY_BYTES, nat->empty, nat->empty_dma);
free_pdn:
	dma_free_coherent(ipa->dev, mem->size, nat->pdn, nat->pdn_dma);
	kfree(nat);
	return ret;
}

void ipa_ipacm_nat_stop(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;
	bool dereg_v4 = false;
	bool dereg_v6ct = false;

	if (!nat)
		return;
	scoped_guard(mutex, &nat->lock) {
		if (!nat->online)
			return;
		WRITE_ONCE(nat->online, false);
		if (nat->v4.buffer)
			ipa_nat_buffer_revoke(nat->v4.buffer);
		if (nat->v6ct.buffer)
			ipa_nat_buffer_revoke(nat->v6ct.buffer);
		dereg_v4 = nat->v4.registered;
		dereg_v6ct = nat->v6ct.registered;
		nat->v4.registered = false;
		nat->v6ct.registered = false;
	}
	if (dereg_v6ct)
		misc_deregister(&nat->v6ct.misc);
	if (dereg_v4)
		misc_deregister(&nat->v4.misc);
}

void ipa_ipacm_nat_exit(struct ipa *ipa)
{
	struct ipa_ipacm_nat *nat = ipa->ipacm_nat;
	bool v4_live, v6ct_live;

	if (!nat)
		return;
	ipa_ipacm_nat_stop(ipa);
	ipa->ipacm_nat = NULL;
	v4_live = nat->v4.state == IPA_NAT_ACTIVE ||
		  nat->v4.state == IPA_NAT_RESET_REQUIRED;
	v6ct_live = nat->v6ct.state == IPA_NAT_ACTIVE ||
		    nat->v6ct.state == IPA_NAT_RESET_REQUIRED;
	if (v4_live || v6ct_live) {
		dev_err(ipa->dev, "IPA connection table still active, retaining DMA memory\n");
		return;
	}
	if (nat->v4.buffer)
		ipa_nat_buffer_free(ipa->dev, nat->v4.buffer);
	if (nat->v6ct.buffer)
		ipa_nat_buffer_free(ipa->dev, nat->v6ct.buffer);
	dma_free_coherent(ipa->dev, IPA_NAT_EMPTY_BYTES, nat->empty, nat->empty_dma);
	dma_free_coherent(ipa->dev, nat->pdn_mem->size, nat->pdn, nat->pdn_dma);
	kref_put(&nat->ref, ipa_nat_free);
}
