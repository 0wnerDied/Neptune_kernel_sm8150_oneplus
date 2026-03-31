// SPDX-License-Identifier: GPL-2.0-only
/*
 * Debug helper used to dump the stage-2 pagetables of the system and their
 * associated permissions.
 *
 * Copyright (C) Google, 2024
 * Author: Sebastian Ene <sebastianene@google.com>
 */
#include <linux/debugfs.h>
#include <linux/kvm_host.h>
#include <linux/seq_file.h>

#include <asm/cpufeature.h>
#include <asm/kvm_mmu.h>
#include <asm/kvm_pgtable.h>
#include <asm/kvm_pkvm.h>
#include <asm/ptdump.h>

#define MARKERS_LEN		2
#define KVM_PGTABLE_MAX_LEVELS	(KVM_PGTABLE_LAST_LEVEL + 1)
#define S2FNAMESZ		sizeof("nested_mmu0000")
#define MAX_LOG_PAGES		10

struct kvm_ptdump_guest_state {
	struct kvm_s2_mmu	*mmu;
	struct ptdump_pg_state	parser_state;
	struct addr_marker	ipa_marker[MARKERS_LEN];
	struct ptdump_pg_level	level[KVM_PGTABLE_MAX_LEVELS];
	struct pkvm_ptdump_log_hdr	*log_pages;
};

static const struct ptdump_prot_bits stage2_pte_bits[] = {
	{
		.mask	= PTE_VALID,
		.val	= PTE_VALID,
		.set	= " ",
		.clear	= "F",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_LO_S2_S2AP_R,
		.val	= KVM_PTE_LEAF_ATTR_LO_S2_S2AP_R,
		.set	= "R",
		.clear	= " ",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_LO_S2_S2AP_W,
		.val	= KVM_PTE_LEAF_ATTR_LO_S2_S2AP_W,
		.set	= "W",
		.clear	= " ",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_HI_S2_XN,
		.val	= 0b00UL << __bf_shf(KVM_PTE_LEAF_ATTR_HI_S2_XN),
		.set	= "px ux ",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_HI_S2_XN,
		.val	= 0b01UL << __bf_shf(KVM_PTE_LEAF_ATTR_HI_S2_XN),
		.set	= "PXNux ",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_HI_S2_XN,
		.val	= 0b10UL << __bf_shf(KVM_PTE_LEAF_ATTR_HI_S2_XN),
		.set	= "PXNUXN",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_HI_S2_XN,
		.val	= 0b11UL << __bf_shf(KVM_PTE_LEAF_ATTR_HI_S2_XN),
		.set	= "px UXN",
	},
	{
		.mask	= KVM_PTE_LEAF_ATTR_LO_S2_AF,
		.val	= KVM_PTE_LEAF_ATTR_LO_S2_AF,
		.set	= "AF",
		.clear	= "  ",
	},
	{
		.mask	= PMD_TYPE_MASK,
		.val	= PMD_TYPE_SECT,
		.set	= "BLK",
		.clear	= "   ",
	},
	{
		.mask	= KVM_PGTABLE_PROT_SW0,
		.val	= KVM_PGTABLE_PROT_SW0,
		.set	= "SW0",
		.clear	= "   ",
	},
	{
		.mask	= KVM_PGTABLE_PROT_SW1,
		.val	= KVM_PGTABLE_PROT_SW1,
		.set	= "SW1",
		.clear	= "   ",
	}, {
		.mask	= KVM_INVALID_PTE_TYPE_MASK | PTE_VALID,
		.val	= (u64)KVM_GUEST_INVALID_PTE_TYPE_MMIO << __bf_shf(KVM_INVALID_PTE_TYPE_MASK),
		.set	= "MMIO-GUARD",
		.clear	= "          ",
	},
};

static int kvm_ptdump_visitor(const struct kvm_pgtable_visit_ctx *ctx,
			      enum kvm_pgtable_walk_flags visit)
{
	struct ptdump_pg_state *st = ctx->arg;
	struct ptdump_state *pt_st = &st->ptdump;

	note_page(pt_st, ctx->addr, ctx->level, ctx->old);

	return 0;
}

static int kvm_ptdump_build_levels(struct ptdump_pg_level *level, u32 start_lvl)
{
	u32 i;
	u64 mask;

	if (WARN_ON_ONCE(start_lvl >= KVM_PGTABLE_LAST_LEVEL))
		return -EINVAL;

	mask = 0;
	for (i = 0; i < ARRAY_SIZE(stage2_pte_bits); i++)
		mask |= stage2_pte_bits[i].mask;

	for (i = start_lvl; i < KVM_PGTABLE_MAX_LEVELS; i++) {
		snprintf(level[i].name, sizeof(level[i].name), "%u", i);

		level[i].num	= ARRAY_SIZE(stage2_pte_bits);
		level[i].bits	= stage2_pte_bits;
		level[i].mask	= mask;
	}

	return 0;
}

#define PKVM_HANDLE(kvm) ((kvm) != NULL ? (kvm)->arch.pkvm.handle : 0)

/*
 * Under pKVM the hypervisor owns the stage-2 and the host pgt carries no
 * geometry; ask EL2 (handle 0 is the host's own stage-2). Otherwise read
 * it under mmu_lock: the pgt may go away afterwards, the dump checks again.
 */
static int ptdump_get_ranges(struct kvm_s2_mmu *mmu)
{
	struct kvm *kvm = mmu ? kvm_s2_mmu_to_kvm(mmu) : NULL;

	if (is_protected_kvm_enabled())
		return kvm_call_hyp_nvhe(__pkvm_ptdump, PKVM_HANDLE(kvm),
					 PKVM_PTDUMP_GET_RANGE, NULL);

	guard(read_lock)(&kvm->mmu_lock);
	return mmu->pgt ? mmu->pgt->ia_bits : -ENOENT;
}

static int ptdump_get_level(struct kvm_s2_mmu *mmu)
{
	struct kvm *kvm = mmu ? kvm_s2_mmu_to_kvm(mmu) : NULL;

	if (is_protected_kvm_enabled())
		return kvm_call_hyp_nvhe(__pkvm_ptdump, PKVM_HANDLE(kvm),
					 PKVM_PTDUMP_GET_LEVEL, NULL);

	guard(read_lock)(&kvm->mmu_lock);
	return mmu->pgt ? mmu->pgt->start_level : -ENOENT;
}

static struct kvm_ptdump_guest_state *kvm_ptdump_parser_create(struct kvm_s2_mmu *mmu)
{
	struct kvm_ptdump_guest_state *st;
	int start_level, ret;

	start_level = ptdump_get_level(mmu);
	if (start_level < 0)
		return ERR_PTR(start_level);

	st = kzalloc_obj(struct kvm_ptdump_guest_state, GFP_KERNEL_ACCOUNT);
	if (!st)
		return ERR_PTR(-ENOMEM);

	ret = kvm_ptdump_build_levels(&st->level[0], start_level);
	if (ret) {
		kfree(st);
		return ERR_PTR(ret);
	}

	st->ipa_marker[0].name		= mmu == NULL ? "Host IPA" : "Guest IPA";
	st->ipa_marker[1].start_address = ULONG_MAX;

	st->mmu				= mmu;
	return st;
}

static int kvm_ptdump_guest_show(struct seq_file *m, void *unused)
{
	int ret;
	struct kvm_ptdump_guest_state *st = m->private;
	struct kvm_s2_mmu *mmu = st->mmu;
	struct kvm *kvm = kvm_s2_mmu_to_kvm(mmu);
	struct kvm_pgtable_walker walker = (struct kvm_pgtable_walker) {
		.cb	= kvm_ptdump_visitor,
		.arg	= &st->parser_state,
		.flags	= KVM_PGTABLE_WALK_LEAF,
	};

	guard(write_lock)(&kvm->mmu_lock);
	if (!mmu->pgt)
		return 0;

	st->parser_state = (struct ptdump_pg_state) {
		.marker		= &st->ipa_marker[0],
		.end_address	= BIT(mmu->pgt->ia_bits),
		.level		= -1,
		.pg_level	= &st->level[0],
		.seq		= m,
	};

	if (kvm_is_nested_s2_mmu(kvm, mmu)) {
		if (kvm_s2_mmu_valid(mmu))
			seq_printf(m, "VTCR: 0x%016llx VTTBR: 0x%016llx s2: %s\n",
				   mmu->tlb_vtcr, mmu->tlb_vttbr,
				   mmu->nested_stage2_enabled ? "enabled" : "disabled");
		else
			return 0;
	}

	ret = kvm_pgtable_walk(mmu->pgt, 0, BIT(mmu->pgt->ia_bits), &walker);
	if (ret)
		return ret;
	note_page_flush(&st->parser_state.ptdump);

	return 0;
}

static int kvm_ptdump_guest_open(struct inode *m, struct file *file)
{
	struct kvm_s2_mmu *mmu = m->i_private;
	struct kvm *kvm = kvm_s2_mmu_to_kvm(mmu);
	struct kvm_ptdump_guest_state *st;
	int ret;

	if (!kvm_get_kvm_safe(kvm))
		return -ENOENT;

	st = kvm_ptdump_parser_create(mmu);
	if (IS_ERR(st)) {
		ret = PTR_ERR(st);
		goto err_with_kvm_ref;
	}

	ret = single_open(file, kvm_ptdump_guest_show, st);
	if (!ret)
		return 0;

	kfree(st);
err_with_kvm_ref:
	kvm_put_kvm(kvm);
	return ret;
}

static int kvm_ptdump_guest_close(struct inode *m, struct file *file)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(m->i_private);
	void *st = ((struct seq_file *)file->private_data)->private;

	kfree(st);
	kvm_put_kvm(kvm);

	return single_release(m, file);
}

static const struct file_operations kvm_ptdump_guest_fops = {
	.open		= kvm_ptdump_guest_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= kvm_ptdump_guest_close,
};

static int pkvm_ptdump_alloc_page(struct pkvm_ptdump_log_hdr **log_pages, size_t *num_pages)
{
	struct pkvm_ptdump_log_hdr *p, *it;
	size_t len = 1;

	p = (void *)get_zeroed_page(GFP_KERNEL_ACCOUNT);
	if (!p)
		return -ENOMEM;

	p->pfn_next = INVALID_PTDUMP_PFN;

	if (*log_pages == NULL)
		*log_pages = p;
	else {
		it = *log_pages;
		while (it->pfn_next != INVALID_PTDUMP_PFN) {
			it = pfn_to_kaddr(it->pfn_next);
			len++;
		}
		it->pfn_next = virt_to_pfn(p);
	}

	if (num_pages)
		*num_pages = len;

	return 0;
}

static void pkvm_ptdump_free_pages(struct pkvm_ptdump_log_hdr *log_pages)
{
	struct pkvm_ptdump_log_hdr *tmp;
	u64 log_pfn;

	if (log_pages == NULL)
		return;

	do {
		log_pfn = log_pages->pfn_next;
		tmp = pfn_to_kaddr(log_pfn);
		free_page((unsigned long)log_pages);
		log_pages = tmp;
	} while (log_pfn != INVALID_PTDUMP_PFN);
}

static u64 pkvm_ptdump_unpack_pte(struct pkvm_ptdump_log *log)
{
	return FIELD_PREP(KVM_PTE_VALID, log->valid) |
		FIELD_PREP(KVM_PTE_LEAF_ATTR_LO_S2_S2AP_R, log->r) |
		FIELD_PREP(KVM_PTE_LEAF_ATTR_LO_S2_S2AP_W, log->w) |
		FIELD_PREP(KVM_PTE_LEAF_ATTR_HI_S2_XN, log->xn) |
		FIELD_PREP(KVM_PTE_TYPE, log->table) |
		FIELD_PREP(KVM_PGTABLE_PROT_SW0 | KVM_PGTABLE_PROT_SW1, log->page_state) |
		FIELD_PREP(KVM_INVALID_PTE_TYPE_MASK,
			   log->mmio_guard ? KVM_GUEST_INVALID_PTE_TYPE_MMIO : 0);
}

static int pkvm_ptdump_show(struct seq_file *m, void *unused)
{
	struct kvm_ptdump_guest_state *st = m->private;
	struct kvm *kvm = st->mmu ? kvm_s2_mmu_to_kvm(st->mmu) : NULL;
	struct ptdump_pg_state *parser_state = &st->parser_state;
	struct ptdump_state *pt_st = &parser_state->ptdump;
	struct pkvm_ptdump_log *log = NULL;
	struct pkvm_ptdump_log_hdr *it;
	int ret, ia_bits, i;
	size_t num_pages;

	ia_bits = ptdump_get_ranges(st->mmu);
	if (ia_bits < 0)
		return ia_bits;

	*parser_state = (struct ptdump_pg_state) {
		.marker		= &st->ipa_marker[0],
		.end_address	= BIT(ia_bits),
		.level		= -1,
		.pg_level	= &st->level[0],
		.seq		= m,
	};

retry_dump:
	ret = kvm_call_hyp_nvhe(__pkvm_ptdump, PKVM_HANDLE(kvm),
				PKVM_PTDUMP_WALK_RANGE, st->log_pages);
	if (ret == -ENOMEM) {
		ret = pkvm_ptdump_alloc_page(&st->log_pages, &num_pages);
		if (ret)
			return ret;

		for (i = 0; i < num_pages; i++) {
			ret = pkvm_ptdump_alloc_page(&st->log_pages, NULL);
			if (ret)
				return ret;
		}
		goto retry_dump;
	} else if (ret != 0)
		return ret;

	it = st->log_pages;
	for (;;) {
		for (i = 0; i < it->w_index; i += sizeof(struct pkvm_ptdump_log)) {
			log = (void *)it + sizeof(struct pkvm_ptdump_log_hdr) + i;
			note_page(pt_st, ((unsigned long)log->pfn) << PAGE_SHIFT, log->level,
				  pkvm_ptdump_unpack_pte(log));
		}

		if (it->pfn_next == INVALID_PTDUMP_PFN)
			break;

		it = pfn_to_kaddr(it->pfn_next);
	}
	note_page_flush(pt_st);

	return 0;
}

static int pkvm_ptdump_guest_open(struct inode *m, struct file *file)
{
	struct kvm_s2_mmu *mmu = m->i_private;
	struct kvm *kvm = kvm_s2_mmu_to_kvm(mmu);
	struct kvm_ptdump_guest_state *st;
	int ret;

	if (!kvm_get_kvm_safe(kvm))
		return -ENOENT;

	st = kvm_ptdump_parser_create(mmu);
	if (IS_ERR(st)) {
		ret = PTR_ERR(st);
		goto err_with_kvm_ref;
	}

	pkvm_ptdump_alloc_page(&st->log_pages, NULL);

	ret = single_open(file, pkvm_ptdump_show, st);
	if (!ret)
		return 0;

	pkvm_ptdump_free_pages(st->log_pages);
	kfree(st);
err_with_kvm_ref:
	kvm_put_kvm(kvm);
	return ret;
}

static int pkvm_ptdump_guest_close(struct inode *m, struct file *file)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(m->i_private);
	struct kvm_ptdump_guest_state *st = ((struct seq_file *)file->private_data)->private;

	pkvm_ptdump_free_pages(st->log_pages);
	kfree(st);
	kvm_put_kvm(kvm);

	return single_release(m, file);
}

static const struct file_operations pkvm_ptdump_guest_fops = {
	.open		= pkvm_ptdump_guest_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= pkvm_ptdump_guest_close,
};

static int kvm_pgtable_range_show(struct seq_file *m, void *unused)
{
	int ia_bits = ptdump_get_ranges(m->private);

	if (ia_bits >= 0)
		seq_printf(m, "%2u\n", ia_bits);

	return 0;
}

static int kvm_pgtable_levels_show(struct seq_file *m, void *unused)
{
	int start_level = ptdump_get_level(m->private);

	if (start_level >= 0)
		seq_printf(m, "%1d\n", KVM_PGTABLE_MAX_LEVELS - start_level);

	return 0;
}

static int kvm_pgtable_debugfs_open(struct inode *m, struct file *file,
				    int (*show)(struct seq_file *, void *))
{
	struct kvm_s2_mmu *mmu = m->i_private;
	struct kvm *kvm = kvm_s2_mmu_to_kvm(mmu);
	int ret;

	if (!kvm_get_kvm_safe(kvm))
		return -ENOENT;

	ret = single_open(file, show, mmu);
	if (ret < 0)
		kvm_put_kvm(kvm);
	return ret;
}

static int kvm_pgtable_range_open(struct inode *m, struct file *file)
{
	return kvm_pgtable_debugfs_open(m, file, kvm_pgtable_range_show);
}

static int kvm_pgtable_levels_open(struct inode *m, struct file *file)
{
	return kvm_pgtable_debugfs_open(m, file, kvm_pgtable_levels_show);
}

static int kvm_pgtable_debugfs_close(struct inode *m, struct file *file)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(m->i_private);

	kvm_put_kvm(kvm);
	return single_release(m, file);
}

static const struct file_operations kvm_pgtable_range_fops = {
	.open		= kvm_pgtable_range_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= kvm_pgtable_debugfs_close,
};

static const struct file_operations kvm_pgtable_levels_fops = {
	.open		= kvm_pgtable_levels_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= kvm_pgtable_debugfs_close,
};

void kvm_nested_s2_ptdump_create_debugfs(struct kvm_s2_mmu *mmu, int idx)
{
	char file_name[S2FNAMESZ];

	snprintf(file_name, sizeof(file_name), "nested_mmu%d", idx);

	debugfs_create_file(file_name, 0400,
			    mmu->arch->debugfs_nv_dentry, mmu,
			    &kvm_ptdump_guest_fops);
}

void kvm_s2_ptdump_create_debugfs(struct kvm *kvm)
{
	debugfs_create_file("stage2_page_tables", 0400, kvm->debugfs_dentry,
			    &kvm->arch.mmu, is_protected_kvm_enabled() ?
			    &pkvm_ptdump_guest_fops : &kvm_ptdump_guest_fops);
	debugfs_create_file("ipa_range", 0400, kvm->debugfs_dentry,
			    &kvm->arch.mmu, &kvm_pgtable_range_fops);
	debugfs_create_file("stage2_levels", 0400, kvm->debugfs_dentry,
			    &kvm->arch.mmu, &kvm_pgtable_levels_fops);
	if (cpus_have_final_cap(ARM64_HAS_NESTED_VIRT))
		kvm->arch.debugfs_nv_dentry = debugfs_create_dir("nested", kvm->debugfs_dentry);
}

static int kvm_host_pgtable_range_open(struct inode *m, struct file *file)
{
	return single_open(file, kvm_pgtable_range_show, NULL);
}

static int kvm_host_pgtable_levels_open(struct inode *m, struct file *file)
{
	return single_open(file, kvm_pgtable_levels_show, NULL);
}

static const struct file_operations kvm_host_pgtable_range_fops = {
	.open		= kvm_host_pgtable_range_open,
	.read		= seq_read,
	.release	= single_release,
};

static const struct file_operations kvm_host_pgtable_levels_fops = {
	.open		= kvm_host_pgtable_levels_open,
	.read		= seq_read,
	.release	= single_release,
};

static int kvm_ptdump_host_open(struct inode *m, struct file *file)
{
	struct kvm_ptdump_guest_state *st;
	int ret;

	st = kvm_ptdump_parser_create(NULL);
	if (IS_ERR(st))
		return PTR_ERR(st);

	for (int i = 0; i < MAX_LOG_PAGES; i++)
		pkvm_ptdump_alloc_page(&st->log_pages, NULL);

	ret = single_open(file, pkvm_ptdump_show, st);
	if (!ret)
		return 0;

	pkvm_ptdump_free_pages(st->log_pages);
	kfree(st);
	return ret;
}

static int kvm_ptdump_host_close(struct inode *m, struct file *file)
{
	struct kvm_ptdump_guest_state *st = ((struct seq_file *)file->private_data)->private;

	pkvm_ptdump_free_pages(st->log_pages);
	kfree(st);

	return single_release(m, file);
}

static const struct file_operations kvm_ptdump_host_fops = {
	.open		= kvm_ptdump_host_open,
	.read		= seq_read,
	.release	= kvm_ptdump_host_close,
};

void kvm_s2_ptdump_host_create_debugfs(void)
{
	struct dentry *kvm_debugfs_dir = debugfs_lookup("kvm", NULL);

	debugfs_create_file("host_stage2_page_tables", 0400, kvm_debugfs_dir,
			    NULL, &kvm_ptdump_host_fops);
	debugfs_create_file("ipa_range", 0400, kvm_debugfs_dir, NULL,
			    &kvm_host_pgtable_range_fops);
	debugfs_create_file("stage2_levels", 0400, kvm_debugfs_dir,
			    NULL, &kvm_host_pgtable_levels_fops);
}
