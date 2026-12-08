// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2020 - Google LLC
 * Author: Quentin Perret <qperret@google.com>
 */

#include <linux/arm_ffa.h>
#include <linux/cma.h>
#include <linux/cpu.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/initrd.h>
#include <linux/io.h>
#include <linux/interval_tree_generic.h>
#include <linux/iommu.h>
#include <linux/kmemleak.h>
#include <linux/kvm_host.h>
#include <linux/memblock.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_fdt.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sort.h>

#include <asm/kvm_hyp.h>
#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>
#include <asm/kvm_pkvm_module.h>
#include <asm/text-patching.h>
#include <asm/setup.h>

#include <linux/init_syscalls.h>
#include <uapi/linux/mount.h>

#include <kvm/device.h>

#include "hyp_constants.h"
#include "hyp_trace.h"

#define CREATE_TRACE_POINTS
#include "trace_pkvm.h"

/*
 * Retry the VM creation message for the host for a maximul total
 * amount of times, with sleeps in between. For the first few attempts,
 * do a faster reschedule instead of a full sleep.
 */
#define VM_AVAILABILITY_FAST_RETRIES	5
#define VM_AVAILABILITY_TOTAL_RETRIES	500
#define VM_AVAILABILITY_RETRY_SLEEP_MS	10

#define PKVM_DEVICE_ASSIGN_COMPAT	"pkvm,device-assignment"

DEFINE_STATIC_KEY_FALSE(kvm_protected_mode_initialized);

static phys_addr_t pvmfw_base;
static phys_addr_t pvmfw_size;

static struct pkvm_moveable_reg *moveable_regs = kvm_nvhe_sym(pkvm_moveable_regs);
static struct memblock_region *hyp_memory = kvm_nvhe_sym(hyp_memory);
static unsigned int *hyp_memblock_nr_ptr = &kvm_nvhe_sym(hyp_memblock_nr);

phys_addr_t hyp_mem_base;
phys_addr_t hyp_mem_size;

extern struct pkvm_device *kvm_nvhe_sym(registered_devices);
extern u32 kvm_nvhe_sym(registered_devices_nr);

static int __pkvm_hyp_topup_mc(enum pkvm_topup_id id, struct kvm_hyp_memcache *mc);
static unsigned long pkvm_hyp_reclaim(enum pkvm_topup_id id, unsigned long target);
static unsigned long pkvm_hyp_reclaimable(enum pkvm_topup_id id);

static enum {
	PKVM_HOST_S2_CMA,
	PKVM_HOST_S2_CARVEOUT,
} host_s2_mode;

#ifdef CONFIG_CMA
static struct cma *host_s2_cma;
static size_t host_s2_cma_keep;

static int __init early_kvm_arm_host_s2_cfg(char *arg)
{
	char *opt;

	if (!arg)
		return -EINVAL;

	while ((opt = strsep(&arg, ","))) {
		if (!strcmp(opt, "carveout"))
			host_s2_mode = PKVM_HOST_S2_CARVEOUT;
		else if (!strcmp(opt, "cma"))
			host_s2_mode = PKVM_HOST_S2_CMA;
		else if (!strncmp(opt, "keep=", 5))
			host_s2_cma_keep = memparse(opt + 5, NULL);
		else
			return -EINVAL;
	}

	return 0;
}
early_param("kvm-arm.host_s2", early_kvm_arm_host_s2_cfg);

/*
 * kvm_hyp_reserve() being called way too early for CMA, this function allows to later-on reserve
 * the host stage-2 memory pool for the hypervisor.
 */
int __init pkvm_host_stage2_reserve(void)
{
	if (!kvm_nvhe_sym(host_s2_cma_size))
		return 0;

	if (!cma_alloc(host_s2_cma, cma_get_size(host_s2_cma) >> PAGE_SHIFT, 0, true)) {
		kvm_err("Failed to Reserve CMA memory for host stage-2\n");
		return -ENOMEM;
	}

	return 0;
}

static void __init pkvm_host_stage2_drain(void)
{
	unsigned long reclaimed = 0;

	if (kvm_nvhe_sym(host_s2_cma_size)) {
		unsigned long max = ULONG_MAX;

		if (host_s2_cma_keep) {
			unsigned long reclaimable;

			reclaimable = pkvm_hyp_reclaimable(PKVM_TOPUP_HYP_HOSTS2);
			max = reclaimable - (host_s2_cma_keep >> PAGE_SHIFT);
			/* overflow */
			if (max > reclaimable)
				max = 0;
		}

		if (max)
			reclaimed = pkvm_hyp_reclaim(PKVM_TOPUP_HYP_HOSTS2, max);
	}

	kvm_info("Shrunk Hyp Reserved memory by %lu MiB\n", reclaimed >> (20 - PAGE_SHIFT));
}

static void *__host_stage2_alloc(void *mc, unsigned long order)
{
	struct page *p = cma_alloc(host_s2_cma, 1, 0, true);

	if (!p)
		return NULL;

	return page_to_virt(p);
}

static void __host_stage2_free(void *virt, void *arg, unsigned long order)
{
	WARN_ON(!cma_release(host_s2_cma, virt_to_page(virt), 1));
}

int pkvm_host_stage2_topup(void)
{
	struct kvm_hyp_memcache mc;
	int ret;

	init_hyp_memcache(&mc);
	ret = __topup_hyp_memcache(&mc, 3, __host_stage2_alloc, kvm_host_pa, NULL, 0);
	if (ret && !mc.nr_pages)
		return ret;

	ret = __pkvm_hyp_topup_mc(PKVM_TOPUP_HYP_HOSTS2, &mc);
	if (ret)
		__free_hyp_memcache(&mc, __host_stage2_free, kvm_host_va, NULL);

	return WARN_ON_ONCE(ret);
}
EXPORT_SYMBOL(pkvm_host_stage2_topup);
#else
static void __host_stage2_free(void *virt, void *arg, unsigned long order) { WARN_ON(1); }
static void __init pkvm_host_stage2_drain(void) { }
#endif

static int __init add_hyp_memblock_region(const struct memblock_region *reg)
{
	if (*hyp_memblock_nr_ptr >= HYP_MEMBLOCK_REGIONS)
		return -ENOMEM;

	hyp_memory[*hyp_memblock_nr_ptr] = *reg;
	(*hyp_memblock_nr_ptr)++;

	return 0;
}

static int __init register_memblock_regions(void)
{
	struct memblock_region pvmfw_reg = {
		.base	= pvmfw_base,
		.size	= pvmfw_size,
		.flags	= MEMBLOCK_NOMAP,
	};
	struct memblock_region *reg;
	bool pvmfw_registered = !pvmfw_size;
	int ret;

	for_each_mem_region(reg) {
		/* EL2 binary-searches hyp_memory, so insert pvmfw in address order. */
		if (!pvmfw_registered && pvmfw_base < reg->base + reg->size) {
			if (memblock_addrs_overlap(reg->base, reg->size, pvmfw_base, pvmfw_size)) {
				/* If the pvmfw region overlaps a memblock, it must be a subset */
				if (pvmfw_base < reg->base ||
				    (pvmfw_base + pvmfw_size) > (reg->base + reg->size))
					return -EINVAL;
			} else {
				ret = add_hyp_memblock_region(&pvmfw_reg);
				if (ret)
					return ret;
			}
			pvmfw_registered = true;
		}

		ret = add_hyp_memblock_region(reg);
		if (ret)
			return ret;
	}

	if (!pvmfw_registered)
		return add_hyp_memblock_region(&pvmfw_reg);

	return 0;
}

static int cmp_moveable_reg(const void *p1, const void *p2)
{
	const struct pkvm_moveable_reg *r1 = p1;
	const struct pkvm_moveable_reg *r2 = p2;

	/*
	 * Moveable regions may overlap, so put the largest one first when start
	 * addresses are equal to allow a simpler walk from e.g.
	 * host_stage2_unmap_unmoveable_regs().
	 */
	if (r1->start < r2->start)
		return -1;
	else if (r1->start > r2->start)
		return 1;
	else if (r1->size > r2->size)
		return -1;
	else if (r1->size < r2->size)
		return 1;
	return 0;
}

static void __init sort_moveable_regs(void)
{
	sort(moveable_regs,
	     kvm_nvhe_sym(pkvm_moveable_regs_nr),
	     sizeof(struct pkvm_moveable_reg),
	     cmp_moveable_reg,
	     NULL);
}

static int __init register_moveable_fdt_resource(struct device_node *np,
						 enum pkvm_moveable_reg_type type)
{
	struct resource res;
	u64 start, size;
	unsigned int j = 0;
	unsigned int i = kvm_nvhe_sym(pkvm_moveable_regs_nr);

	while(!of_address_to_resource(np, j, &res)) {
		if (i >= PKVM_NR_MOVEABLE_REGS)
			return -ENOMEM;

		start = res.start;
		size = resource_size(&res);
		if (!PAGE_ALIGNED(start) || !PAGE_ALIGNED(size)) {
			kvm_err("Failed to register '%s': Resource not page-aligned\n",
				np->full_name);
			return -EINVAL;
		}

		moveable_regs[i].start = start;
		moveable_regs[i].size = size;
		moveable_regs[i].type = type;
		i++;
		j++;
	}

	kvm_nvhe_sym(pkvm_moveable_regs_nr) = i;
	return 0;
}

static int __init register_moveable_regions(void)
{
	struct memblock_region *reg;
	struct device_node *np;
	int i = 0, ret = 0, idx;

	for_each_mem_region(reg) {
		if (i >= PKVM_NR_MOVEABLE_REGS)
			return -ENOMEM;
		moveable_regs[i].start = reg->base;
		moveable_regs[i].size = reg->size;
		moveable_regs[i].type = PKVM_MREG_MEMORY;
		i++;
	}
	kvm_nvhe_sym(pkvm_moveable_regs_nr) = i;

	for_each_compatible_node(np, NULL, "pkvm,protected-region") {
		ret = register_moveable_fdt_resource(np, PKVM_MREG_PROTECTED_RANGE);
		if (ret)
			goto out_fail;
	}

	for_each_compatible_node(np, NULL, PKVM_DEVICE_ASSIGN_COMPAT) {
		struct of_phandle_args args;

		idx = 0;
		while (!of_parse_phandle_with_fixed_args(np, "devices", 1, idx, &args)) {
			idx++;
			ret = register_moveable_fdt_resource(args.np, PKVM_MREG_ASSIGN_MMIO);
			of_node_put(args.np);
			if (ret)
				goto out_fail;
		}
	}

	sort_moveable_regs();

	return ret;
out_fail:
	of_node_put(np);
	kvm_nvhe_sym(pkvm_moveable_regs_nr) = 0;
	return ret;
}

static int __init early_hyp_lm_size_mb_cfg(char *arg)
{
	return kstrtoull(arg, 10, &kvm_nvhe_sym(hyp_lm_size_mb));
}
early_param("kvm-arm.hyp_lm_size_mb", early_hyp_lm_size_mb_cfg);

static int __init early_ffa_max_nr_constituents(char *arg)
{
	return kstrtoul(arg, 10, &kvm_nvhe_sym(ffa_max_nr_constituents));
}

early_param("kvm-arm.ffa_max_nr_constituents", early_ffa_max_nr_constituents);

void __init kvm_hyp_reserve(void)
{
	u64 hyp_mem_pages = 0;
	phys_addr_t align;
	int ret;

	if (!is_hyp_mode_available() || is_kernel_in_hyp_mode())
		return;

	if (kvm_get_mode() != KVM_MODE_PROTECTED)
		return;

	ret = register_memblock_regions();
	if (ret) {
		*hyp_memblock_nr_ptr = 0;
		kvm_err("Failed to register hyp memblocks: %d\n", ret);
		return;
	}

	ret = register_moveable_regions();
	if (ret) {
		*hyp_memblock_nr_ptr = 0;
		kvm_err("Failed to register pkvm moveable regions: %d\n", ret);
		return;
	}

	hyp_mem_pages += hyp_s1_pgtable_pages();
	hyp_mem_pages += host_s2_mmio_pgtable_pages();
	hyp_mem_pages += hyp_vm_table_pages();
	hyp_mem_pages += host_s2_pgtable_pages();
	hyp_mem_pages += hyp_vmemmap_pages(STRUCT_HYP_PAGE_SIZE);
	hyp_mem_pages += hyp_ffa_proxy_pages();
	hyp_mem_pages += pkvm_iommu_pages();
	hyp_mem_pages++; /* hyp_ppages */

	hyp_mem_size = hyp_mem_pages * PAGE_SIZE;

	/*
	 * Try to allocate a PMD-aligned region to reduce TLB pressure once
	 * this is unmapped from the host stage-2, and fallback to PAGE_SIZE.
	 */
#ifdef CONFIG_CMA
	align = max(PMD_SIZE, CMA_MIN_ALIGNMENT_BYTES);
#else
	align = PMD_SIZE;
#endif

again:
	hyp_mem_base = memblock_phys_alloc(ALIGN(hyp_mem_size, align), align);
	if (!hyp_mem_base) {
		align = PAGE_SIZE;
		goto again;
	}

	hyp_mem_size = ALIGN(hyp_mem_size, align);
	kvm_info("Reserved %lld MiB at 0x%llx\n", hyp_mem_size >> 20, hyp_mem_base);

#ifdef CONFIG_CMA
	if (host_s2_mode == PKVM_HOST_S2_CARVEOUT)
		return;

	/*
	 * Even though only the host s2 is reclaimable, cover the entire
	 * carveout with a CMA region as it has the same alignment requirements.
	 */
	ret = cma_init_reserved_mem(hyp_mem_base, hyp_mem_size, 0, "pkvm,host_s2_cma",
				    &host_s2_cma);
	if (ret) {
		kvm_err("Failed to init CMA region for host stage-2 (%d)\n", ret);
		return;
	}

	/* Place the reclaimable host stage-2 region at the end of the carveout */
	kvm_nvhe_sym(host_s2_cma_base) = hyp_mem_base +
					((hyp_mem_pages - host_s2_pgtable_pages()) * PAGE_SIZE);
	kvm_nvhe_sym(host_s2_cma_size) = hyp_mem_size - (kvm_nvhe_sym(host_s2_cma_base) -
					hyp_mem_base);

	hyp_mem_size = kvm_nvhe_sym(host_s2_cma_base) - hyp_mem_base;
#endif
}

static int __pkvm_hyp_topup_mc(enum pkvm_topup_id id, struct kvm_hyp_memcache *mc)
{
	struct arm_smccc_res res;
	int ret;

	do {
		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_hyp_topup), id, mc->head,
				  mc->nr_pages, &res);
		if (WARN_ON_ONCE(res.a0 != SMCCC_RET_SUCCESS))
			return -EINVAL;

		ret = res.a1;
		mc->nr_pages = res.a2 >> 8;
		mc->head = res.a3;

		if (!ret)
			break;

		ret = __pkvm_handle_smccc_req(&res, NULL);
	} while (!ret);

	return ret;
}

int pkvm_hyp_topup_gfp(enum pkvm_topup_id id, unsigned long nr_pages,
		       unsigned long sz_alloc, gfp_t gfp)
{
	struct kvm_hyp_memcache mc;
	int ret;

	init_hyp_memcache(&mc);
	ret = topup_hyp_memcache_gfp(&mc, nr_pages, get_order(sz_alloc), gfp);
	if (ret)
		goto err;

	ret = __pkvm_hyp_topup_mc(id, &mc);
err:
	free_hyp_memcache(&mc);
	return ret;
}

static int pkvm_hyp_topup(enum pkvm_topup_id id, unsigned long nr_pages)
{
	return pkvm_hyp_topup_gfp(id, nr_pages, PAGE_SIZE, GFP_KERNEL);
}

static unsigned long __pkvm_hyp_reclaim(enum pkvm_topup_id id, unsigned long target)
{
	struct kvm_hyp_memcache mc;
	struct arm_smccc_res res;
	unsigned long reclaimed;

	arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_hyp_reclaim), id, target, &res);
	if (WARN_ON_ONCE(res.a0 != SMCCC_RET_SUCCESS) || WARN_ON_ONCE(res.a1))
		return 0;

	init_hyp_memcache(&mc);
	mc.head = res.a2;
	mc.nr_pages = reclaimed = res.a3;
	if (id == PKVM_TOPUP_HYP_HOSTS2)
		__free_hyp_memcache(&mc, __host_stage2_free, kvm_host_va, NULL);
	else
		free_hyp_memcache(&mc);

	return reclaimed;
}

static unsigned long pkvm_hyp_reclaim(enum pkvm_topup_id id, unsigned long target)
{
	unsigned long reclaimed = 0;

	while (reclaimed < target) {
		/* Arbitrary limit to avoid blocking in EL2 for too long */
		unsigned long r = __pkvm_hyp_reclaim(id, min(target - reclaimed, 16));

		if (!r)
			break;

		reclaimed += r;
		if (reclaimed >= target)
			break;

		cond_resched();
	}

	return reclaimed;
}

static unsigned long pkvm_hyp_reclaimable(enum pkvm_topup_id id)
{
	return kvm_call_hyp_nvhe(__pkvm_hyp_reclaimable, id);
}

static void __pkvm_destroy_hyp_vm(struct kvm *kvm)
{
	if (pkvm_hyp_vm_is_created(kvm)) {
		WARN_ON(kvm_call_hyp_nvhe(__pkvm_finalize_teardown_vm,
					  kvm->arch.pkvm.handle));
	} else if (kvm->arch.pkvm.handle) {
		/*
		 * The VM could have been reserved but hyp initialization has
		 * failed. Make sure to unreserve it.
		 */
		kvm_call_hyp_nvhe(__pkvm_unreserve_vm, kvm->arch.pkvm.handle);
	}

	kvm->arch.pkvm.handle = 0;
	kvm->arch.pkvm.is_created = false;
	atomic64_sub(kvm->arch.pkvm.stage2_teardown_mc.nr_pages << PAGE_SHIFT,
		     &kvm->stat.protected_hyp_mem);
	free_hyp_memcache(&kvm->arch.pkvm.stage2_teardown_mc);
	pkvm_iommu_guest_free_mc(&kvm->arch.pkvm.teardown_iommu_mc);
}

static int __pkvm_create_hyp_vcpu(struct kvm_vcpu *vcpu)
{
	pkvm_handle_t handle = vcpu->kvm->arch.pkvm.handle;
	int ret;

	init_hyp_stage2_memcache(&vcpu->arch.stage2_mc);

	ret = pkvm_call_hyp_req(__pkvm_init_vcpu, handle, vcpu);
	if (ret)
		return ret;

	/*
	 * Mirror EL2's seeding of power_state from mp_state. The hyp vCPU is
	 * published, so take mp_state_lock against kvm_psci_vcpu_on().
	 */
	if (vcpu_is_protected(vcpu)) {
		spin_lock(&vcpu->arch.mp_state_lock);
		if (kvm_arm_vcpu_stopped(vcpu))
			WRITE_ONCE(vcpu->arch.mp_state.mp_state, KVM_MP_STATE_UNINITIALIZED);
		spin_unlock(&vcpu->arch.mp_state_lock);
	}

	vcpu_set_flag(vcpu, VCPU_PKVM_FINALIZED);

	return 0;
}

/* __pkvm_notify_guest_vm_avail_retry - notify secure of the VM state change
 * @kvm: the kvm structure
 * @availability_msg: the VM state that will be notified
 *
 * Returns: 0 when the notification is sent with success, -EINTR or -EAGAIN if
 * the destruction notification is interrupted and retries exceeded and
 * a positive value indicating the remaining jiffies when the creation
 * notification is sent but interrupted.
 */
static int __pkvm_notify_guest_vm_avail_retry(struct kvm *kvm, u32 availability_msg)
{
	int ret, retries;
	long timeout;

	if (!kvm->arch.pkvm.ffa_support)
		return 0;

	for (retries = 0; retries < VM_AVAILABILITY_TOTAL_RETRIES; retries++) {
		ret = kvm_call_hyp_nvhe(__pkvm_notify_guest_vm_avail,
					kvm->arch.pkvm.handle);
		if (!ret)
			return 0;
		else if (ret != -EINTR && ret != -EAGAIN)
			return ret;

		if (retries < VM_AVAILABILITY_FAST_RETRIES) {
			cond_resched();
		} else if (availability_msg == FFA_VM_DESTRUCTION_MSG) {
			msleep(VM_AVAILABILITY_RETRY_SLEEP_MS);
		} else {
			timeout = msecs_to_jiffies(VM_AVAILABILITY_RETRY_SLEEP_MS);
			timeout = schedule_timeout_killable(timeout);
			if (timeout) {
				/*
				 * The timer did not expire,
				 * most likely because the
				 * process was killed.
				 */
				return ret;
			}
		}
	}

	return ret;
}

/*
 * Allocates and donates memory for hypervisor VM structs at EL2.
 *
 * Allocates space for the VM state, which includes the hyp vm as well as
 * the hyp vcpus.
 *
 * Stores an opaque handler in the kvm struct for future reference.
 *
 * Return 0 on success, negative error code on failure.
 */
static int __pkvm_create_hyp_vm(struct kvm *kvm)
{
	size_t pgd_sz;
	void *pgd;
	int ret;

	if (kvm->created_vcpus < 1)
		return -EINVAL;

	pgd_sz = kvm_pgtable_stage2_pgd_size(kvm->arch.mmu.vtcr);

	/*
	 * The PGD pages will be reclaimed using a hyp_memcache which implies
	 * page granularity. So, use alloc_pages_exact() to get individual
	 * refcounts.
	 */
	pgd = alloc_pages_exact(pgd_sz, GFP_KERNEL_ACCOUNT);
	if (!pgd)
		return -ENOMEM;
	atomic64_add(pgd_sz, &kvm->stat.protected_hyp_mem);

	ret = pkvm_call_hyp_req(__pkvm_init_vm, kvm, pgd);
	if (ret)
		goto free_pgd;

	kvm->arch.pkvm.is_created = true;
	init_hyp_stage2_memcache(&kvm->arch.pkvm.stage2_teardown_mc);
	kvm_account_pgtable_pages(pgd, pgd_sz / PAGE_SIZE);

	return __pkvm_notify_guest_vm_avail_retry(kvm, FFA_VM_CREATION_MSG);
free_pgd:
	free_pages_exact(pgd, pgd_sz);
	atomic64_sub(pgd_sz, &kvm->stat.protected_hyp_mem);
	return ret;
}

bool pkvm_hyp_vm_is_created(struct kvm *kvm)
{
	/*
	 * Serialised by config_lock/slots_lock, or by VM lifecycle at
	 * teardown, so a plain read suffices.
	 */
	return kvm->arch.pkvm.is_created;
}

int pkvm_create_hyp_vm(struct kvm *kvm)
{
	int ret = 0;

	/*
	 * Synchronise with kvm_arch_prepare_memory_region(), as we
	 * prevent memslot modifications on a pVM that has been run.
	 */
	mutex_lock(&kvm->slots_lock);
	mutex_lock(&kvm->arch.config_lock);
	if (!pkvm_hyp_vm_is_created(kvm))
		ret = __pkvm_create_hyp_vm(kvm);
	mutex_unlock(&kvm->arch.config_lock);
	mutex_unlock(&kvm->slots_lock);

	return ret;
}

int pkvm_create_hyp_vcpu(struct kvm_vcpu *vcpu)
{
	int ret = 0;

	mutex_lock(&vcpu->kvm->arch.config_lock);
	if (!vcpu_get_flag(vcpu, VCPU_PKVM_FINALIZED))
		ret = __pkvm_create_hyp_vcpu(vcpu);
	mutex_unlock(&vcpu->kvm->arch.config_lock);

	return ret;
}

void pkvm_destroy_hyp_vm(struct kvm *kvm)
{
	mutex_lock(&kvm->arch.config_lock);
	__pkvm_destroy_hyp_vm(kvm);
	mutex_unlock(&kvm->arch.config_lock);
}

int pkvm_init_host_vm(struct kvm *kvm)
{
	int ret;

	/* Reserve the VM in hyp and obtain a hyp handle for the VM. */
	ret = kvm_call_hyp_nvhe(__pkvm_reserve_vm);
	if (ret < 0)
		return ret;

	kvm->arch.pkvm.handle = ret;
	kvm->arch.pkvm.pvmfw_load_addr = PVMFW_INVALID_LOAD_ADDR;

	return 0;
}

static int pkvm_register_device(struct of_phandle_args *args,
				struct pkvm_device *dev)
{
	struct device_node *np = args->np;
	struct of_phandle_args iommu_spec;
	u32 group_id = args->args[0];
	struct resource res;
	u64 base, size;
	pkvm_handle_t iommu_id;
	unsigned int j = 0;
	int ret;

	/* Parse regs */
	while (!of_address_to_resource(np, j, &res)) {
		if (j >= PKVM_DEVICE_MAX_RESOURCE)
			return -E2BIG;

		base = res.start;
		size = resource_size(&res);
		if (!PAGE_ALIGNED(base) || !PAGE_ALIGNED(size))
			return -EINVAL;

		dev->resources[j].base = base;
		dev->resources[j].size = size;
		j++;
	}
	dev->nr_resources = j;

	/* Parse iommus */
	j = 0;
	while (!of_parse_phandle_with_args(np, "iommus",
					   "#iommu-cells",
					   j, &iommu_spec)) {
		u64 endpoint;

		if (j >= PKVM_DEVICE_MAX_IOMMU) {
			of_node_put(iommu_spec.np);
			return -E2BIG;
		}

		if (iommu_spec.args_count != 1) {
			/* Unknown binding, check if the driver knows it. */
			if (pkvm_get_iommu_endpoint(&iommu_spec, &endpoint)) {
				kvm_err("[Devices] Unsupported binding for %s, expected <&iommu id>",
					np->full_name);
				of_node_put(iommu_spec.np);
				return -EINVAL;
			}
		} else {
			endpoint = iommu_spec.args[0];
		}

		ret = pkvm_get_iommu_id_by_of(iommu_spec.np, &iommu_id);
		of_node_put(iommu_spec.np);
		if (ret)
			return ret;

		dev->iommus[j].id = iommu_id;
		dev->iommus[j].endpoint = endpoint;
		j++;
	}

	dev->nr_iommus = j;
	dev->ctxt = NULL;
	dev->group_id = group_id;

	return 0;
}

static int pkvm_init_devices(void)
{
	struct device_node *np;
	int idx = 0, ret = 0, dev_cnt = 0;
	size_t dev_sz;
	struct pkvm_device *dev_base;

	for_each_compatible_node (np, NULL, PKVM_DEVICE_ASSIGN_COMPAT) {
		struct of_phandle_args args;
		int cnt = 0;

		while (!of_parse_phandle_with_fixed_args(np, "devices", 1, cnt, &args)) {
			cnt++;
			of_node_put(args.np);
		}
		dev_cnt += cnt;
	}
	kvm_info("Found %d assignable devices", dev_cnt);

	if (!dev_cnt)
		return 0;

	dev_sz = PAGE_ALIGN(size_mul(sizeof(struct pkvm_device), dev_cnt));

	dev_base = alloc_pages_exact(dev_sz, GFP_KERNEL_ACCOUNT | __GFP_ZERO);

	if (!dev_base)
		return -ENOMEM;

	for_each_compatible_node(np, NULL, PKVM_DEVICE_ASSIGN_COMPAT) {
		struct of_phandle_args args;
		int cnt = 0;

		while (!of_parse_phandle_with_fixed_args(np, "devices", 1, cnt, &args)) {
			ret = pkvm_register_device(&args, &dev_base[idx]);
			of_node_put(args.np);
			if (ret) {
				of_node_put(np);
				goto out_free;
			}
			cnt++;
			idx++;
		}
	}

	kvm_nvhe_sym(registered_devices_nr) = dev_cnt;
	kvm_nvhe_sym(registered_devices) = dev_base;

	return kvm_call_hyp_nvhe(__pkvm_devices_init);

out_free:
	free_pages_exact(dev_base, dev_sz);
	return ret;
}

static void __init _kvm_host_prot_finalize(void *arg)
{
	int *err = arg;

	/*
	 * After __pkvm_prot_finalize, access to the hypervisor copy of
	 * kvm_host_data is lost. Save it into the host-accessible version.
	 */
	*this_cpu_ptr(&kvm_host_data) = *this_cpu_ptr_nvhe_sym(kvm_host_data);

	if (WARN_ON(kvm_call_hyp_nvhe(__pkvm_prot_finalize)))
		WRITE_ONCE(*err, -EINVAL);
}

static int __init pkvm_drop_host_privileges(void)
{
	int ret = 0;
	int cpu;

	/*
	 * Prevent races between this function and the CPU hotplug path for
	 * kvm_hyp_vector and kvm_protected_mode_initialized.

	 * After this point, new CPUs will most likely use HYP_VECTOR_INDIRECT.
	 */
	guard(cpus_read_lock)();

	for_each_possible_cpu(cpu) {
		if (!cpu_online(cpu))
			set_bit(KVM_HOST_DATA_FLAG_PKVM_LATE_CPU,
				&per_cpu_ptr_hyp_sym(kvm_host_data, cpu)->flags);
	}

	kvm_call_hyp_nvhe(__pkvm_late_cpus_finalize);

	/*
	 * Flip the static key upfront as that may no longer be possible
	 * once the host stage 2 is installed.
	 */
	static_branch_enable_cpuslocked(&kvm_protected_mode_initialized);
	on_each_cpu(_kvm_host_prot_finalize, &ret, 1);
	return ret;
}

#ifdef CONFIG_NVHE_EL2_DEBUG
static void __init __pkvm_ownership_selftest(unsigned long page_order,
					     unsigned long pgtable,
					     unsigned long pgtable_order)
{
	unsigned long nr_pages = 1UL << page_order;
	unsigned long page;
	int ret = -ENOMEM;

	/* Page whose ownership will be tested */
	page = __get_free_pages(GFP_KERNEL, page_order);
	if (page)
		ret = kvm_call_hyp_nvhe(__pkvm_ownership_selftest,
					virt_to_pfn((void *)page), nr_pages,
					virt_to_pfn((void *)pgtable), 1 << pgtable_order);
	if (ret)
		kvm_err("pKVM ownership selftest (order=%ld) failed (%d)\n", page_order, ret);

	free_pages(page, page_order);
}

static void __init pkvm_ownership_selftest(void)
{
	unsigned long pgtable_order = 5;
	unsigned long pgtable = 0;

	/* Memory for the VM page-table */
	pgtable = __get_free_pages(GFP_KERNEL, pgtable_order);
	if (!pgtable)
		return;

	__pkvm_ownership_selftest(0, pgtable, pgtable_order);
	__pkvm_ownership_selftest(PMD_ORDER, pgtable, pgtable_order);

	free_pages(pgtable, pgtable_order);
}

static void __init pkvm_hyp_alloc_selftest(void)
{
	int ret = pkvm_call_hyp_req(__pkvm_hyp_alloc_selftest);
	unsigned long reclaimed;

	reclaimed = pkvm_hyp_reclaim(PKVM_TOPUP_HYP_ALLOC_SELFTEST, ULONG_MAX);

	/* On failure, not all the pages may be reclaimable */
	if (!ret)
		WARN_ON(reclaimed != 6 /* SELFTEST_MAX_PAGES */);
	else
		kvm_err("pKVM hyp allocator selftest failed (%d)\n", ret);
}

static void __init pkvm_selftests(void)
{
	pkvm_ownership_selftest();
	pkvm_hyp_alloc_selftest();
}
#else
static void __init pkvm_selftests(void) { }
#endif

static unsigned long pkvm_shrinker_count(struct shrinker *shrink, struct shrink_control *sc)
{
	unsigned long reclaimable = 0;
	int id;

	for (id = 0; id < NR_PKVM_TOPUP_HYP_IDS; id++)
		reclaimable += pkvm_hyp_reclaimable(id);

	return reclaimable ?: SHRINK_EMPTY;
}

static unsigned long pkvm_shrinker_scan(struct shrinker *shrink, struct shrink_control *sc)
{
	unsigned long reclaimed = 0;
	int id;

	sc->nr_scanned = 0;

	for (id = 0; id < NR_PKVM_TOPUP_HYP_IDS; id++) {
		unsigned long r = pkvm_hyp_reclaim(id, sc->nr_to_scan - sc->nr_scanned);

		reclaimed += r;
		sc->nr_scanned += r;
		if (sc->nr_scanned >= sc->nr_to_scan)
			break;
	}

	return reclaimed ?: SHRINK_STOP;
}

static int __init pkvm_firmware_rmem_clear(void);

static int __init finalize_pkvm(void)
{
	struct shrinker *pkvm_shrinker;
	int ret;

	if (!is_protected_kvm_enabled() || !is_kvm_arm_initialised()) {
		pkvm_firmware_rmem_clear();
		return 0;
	}

	pkvm_selftests();

	/*
	 * Modules can play an essential part in the pKVM protection. All of
	 * them must properly load to enable protected VMs.
	 */
	if (IS_ENABLED(CONFIG_MODULES) && pkvm_load_early_modules())
		pkvm_firmware_rmem_clear();

	ret = pkvm_iommu_init_driver();
	if (ret)
		pkvm_firmware_rmem_clear();

	ret = pkvm_init_devices();
	if (ret) {
		pr_err("Failed to init kvm devices %d\n", ret);
		pkvm_firmware_rmem_clear();
	}

	/*
	 * Exclude HYP sections from kmemleak so that they don't get peeked
	 * at, which would end badly once inaccessible.
	 */
	kmemleak_free_part(__hyp_bss_start, __hyp_bss_end - __hyp_bss_start);
	kmemleak_free_part(__hyp_data_start, __hyp_data_end - __hyp_data_start);
	kmemleak_free_part(__hyp_rodata_start, __hyp_rodata_end - __hyp_rodata_start);
	kmemleak_free_part_phys(hyp_mem_base, hyp_mem_size + kvm_nvhe_sym(host_s2_cma_size));

	kvm_s2_ptdump_host_create_debugfs();

	pkvm_host_stage2_drain();

	ret = pkvm_drop_host_privileges();
	if (ret) {
		pr_err("Failed to finalize Hyp protection: %d\n", ret);
		BUG();
	}

	pkvm_shrinker = shrinker_alloc(0, "pkvm");
	if (pkvm_shrinker) {
		pkvm_shrinker->count_objects = pkvm_shrinker_count;
		pkvm_shrinker->scan_objects = pkvm_shrinker_scan;
		shrinker_register(pkvm_shrinker);
	} else {
		kvm_err("Failed to register shrinker for pKVM\n");
	}

	return 0;
}
device_initcall_sync(finalize_pkvm);

int pkvm_enable_smc_forwarding(struct file *kvm_file)
{
	struct kvm *kvm;

	if (!file_is_kvm(kvm_file))
		return -EINVAL;

	kvm = kvm_file->private_data;
	kvm->arch.pkvm.smc_forwarded = true;

	return 0;
}
EXPORT_SYMBOL(pkvm_enable_smc_forwarding);

static int __init pkvm_firmware_rmem_err(struct reserved_mem *rmem,
					 const char *reason)
{
	phys_addr_t end = rmem->base + rmem->size;

	kvm_err("Ignoring pkvm guest firmware memory reservation [%pa - %pa]: %s\n",
		&rmem->base, &end, reason);
	return -EINVAL;
}

static int __init pkvm_firmware_rmem_init(unsigned long node,
					  struct reserved_mem *rmem)
{
	if (pvmfw_size)
		return pkvm_firmware_rmem_err(rmem, "duplicate reservation");

	if (!of_get_flat_dt_prop(node, "no-map", NULL))
		return pkvm_firmware_rmem_err(rmem, "missing \"no-map\" property");

	if (of_get_flat_dt_prop(node, "reusable", NULL))
		return pkvm_firmware_rmem_err(rmem, "\"reusable\" property unsupported");

	if (!PAGE_ALIGNED(rmem->base))
		return pkvm_firmware_rmem_err(rmem, "base is not page-aligned");

	if (!PAGE_ALIGNED(rmem->size))
		return pkvm_firmware_rmem_err(rmem, "size is not page-aligned");

	pvmfw_size = kvm_nvhe_sym(pvmfw_size) = rmem->size;
	pvmfw_base = kvm_nvhe_sym(pvmfw_base) = rmem->base;
	return 0;
}

static const struct reserved_mem_ops pkvm_firmware_rmem_ops = {
	.node_init = pkvm_firmware_rmem_init,
};

RESERVEDMEM_OF_DECLARE(pkvm_firmware, "linux,pkvm-guest-firmware-memory",
		       &pkvm_firmware_rmem_ops);

static int __init pkvm_firmware_rmem_clear(void)
{
	void *addr;
	phys_addr_t size;

	if (likely(!pvmfw_size))
		return 0;

	kvm_info("Clearing pKVM firmware memory\n");
	size = pvmfw_size;
	addr = memremap(pvmfw_base, size, MEMREMAP_WB);

	pvmfw_size = kvm_nvhe_sym(pvmfw_size) = 0;
	pvmfw_base = kvm_nvhe_sym(pvmfw_base) = 0;

	if (!addr)
		return -EINVAL;

	memset(addr, 0, size);
	dcache_clean_poc((unsigned long)addr, (unsigned long)addr + size);
	memunmap(addr);
	return 0;
}

static int pkvm_vm_ioctl_set_fw_ipa(struct kvm *kvm, u64 ipa)
{
	int ret = 0;

	if (!pvmfw_size)
		return -EINVAL;

	mutex_lock(&kvm->lock);
	if (pkvm_hyp_vm_is_created(kvm)) {
		ret = -EBUSY;
		goto out_unlock;
	}

	kvm->arch.pkvm.pvmfw_load_addr = ipa;
out_unlock:
	mutex_unlock(&kvm->lock);
	return ret;
}

static u32 pkvm_get_ffa_version(void)
{
	static u32 ffa_version;
	u32 ret;

	ret = READ_ONCE(ffa_version);
	if (ret)
		return ret;

	ret = kvm_call_hyp_nvhe(__pkvm_host_get_ffa_version);
	WRITE_ONCE(ffa_version, ret);
	return ret;

}

static int pkvm_vm_ioctl_info(struct kvm *kvm,
			      struct kvm_protected_vm_info __user *info)
{
	struct kvm_protected_vm_info kinfo = {
		.firmware_size = pvmfw_size,
		.ffa_version = pkvm_get_ffa_version(),
	};

	return copy_to_user(info, &kinfo, sizeof(kinfo)) ? -EFAULT : 0;
}

static int pkvm_vm_ioctl_ffa_support(struct kvm *kvm, u32 enable)
{
	int ret = 0;
	u32 ffa_version;

	/* Restrict userspace from having an IPC channel over FF-A with secure */
	if (!capable(CAP_IPC_OWNER))
		return -EPERM;

	/*
	 * If the host hasn't negotiated a version don't enable the
	 * FF-A capability.
	 */
	ffa_version = pkvm_get_ffa_version();
	if (!ffa_version)
		return -EINVAL;

	mutex_lock(&kvm->arch.config_lock);
	if (pkvm_hyp_vm_is_created(kvm)) {
		ret = -EBUSY;
		goto out_unlock;
	}

	kvm->arch.pkvm.ffa_support = enable;
out_unlock:
	mutex_unlock(&kvm->arch.config_lock);
	return ret;
}

int pkvm_vm_ioctl_enable_cap(struct kvm *kvm, struct kvm_enable_cap *cap)
{
	if (!kvm_vm_is_protected(kvm))
		return -EINVAL;

	if (cap->args[1] || cap->args[2] || cap->args[3])
		return -EINVAL;

	switch (cap->flags) {
	case KVM_CAP_ARM_PROTECTED_VM_FLAGS_SET_FW_IPA:
		return pkvm_vm_ioctl_set_fw_ipa(kvm, cap->args[0]);
	case KVM_CAP_ARM_PROTECTED_VM_FLAGS_INFO:
		return pkvm_vm_ioctl_info(kvm, (void __force __user *)cap->args[0]);
	case KVM_CAP_ARM_PROTECTED_VM_FLAGS_SET_FFA:
		return pkvm_vm_ioctl_ffa_support(kvm, cap->args[0]);
	default:
		return -EINVAL;
	}

	return 0;
}

static u64 __pkvm_mapping_start(struct pkvm_mapping *m)
{
	return m->gfn * PAGE_SIZE;
}

static u64 __pkvm_mapping_end(struct pkvm_mapping *m)
{
	return (m->gfn + m->nr_pages) * PAGE_SIZE - 1;
}

INTERVAL_TREE_DEFINE(struct pkvm_mapping, node, u64, __subtree_last,
		     __pkvm_mapping_start, __pkvm_mapping_end, /* empty */,
		     pkvm_mapping);

/*
 * __tmp is updated to iter_first(pkvm_mappings) *before* entering the body of the loop to allow
 * freeing of __map inline.
 */
#define for_each_mapping_in_range_safe(__pgt, __start, __end, __map)				\
	for (struct pkvm_mapping *__tmp = pkvm_mapping_iter_first(&(__pgt)->pkvm_mappings,	\
								  __start, __end - 1);		\
	     __tmp && ({									\
				__map = __tmp;							\
				__tmp = pkvm_mapping_iter_next(__map, __start, __end - 1);	\
				true;								\
		       });									\
	    )

static void pkvm_mapping_free_spares(struct list_head *spares)
{
	struct pkvm_mapping *m, *tmp;

	list_for_each_entry_safe(m, tmp, spares, list) {
		list_del(&m->list);
		kfree(m);
	}
}

static int pkvm_mapping_alloc_spares(struct list_head *head, u64 nr_spares)
{
	struct pkvm_mapping *m;

	while (nr_spares--) {
		m = kzalloc_obj(*m, GFP_KERNEL_ACCOUNT);
		if (!m) {
			pkvm_mapping_free_spares(head);
			return -ENOMEM;
		}

		list_add(&m->list, head);
	}

	return 0;
}

static void pkvm_mapping_split(struct pkvm_mapping *mapping, struct kvm_pgtable *pgt,
			       struct list_head *spares)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	u64 nr_pages = mapping->nr_pages - 1;
	gfn_t gfn = mapping->gfn + 1;
	u64 pfn = mapping->pfn + 1;

	lockdep_assert_held_write(&kvm->mmu_lock);

	pkvm_mapping_remove(mapping, &pgt->pkvm_mappings);
	mapping->nr_pages = 1;
	pkvm_mapping_insert(mapping, &pgt->pkvm_mappings);

	while (nr_pages--) {
		struct pkvm_mapping *m;

		if (WARN_ON(list_empty(spares)))
			break;

		m = list_first_entry(spares, struct pkvm_mapping, list);
		list_del(&m->list);

		m->nr_pages = 1;
		m->gfn = gfn++;
		m->pfn = pfn++;

		pkvm_mapping_insert(m, &pgt->pkvm_mappings);
	}
}

int pkvm_pgtable_stage2_init(struct kvm_pgtable *pgt, struct kvm_s2_mmu *mmu,
			     struct kvm_pgtable_mm_ops *mm_ops, struct kvm_pgtable_pte_ops *pte_ops)
{
	pgt->pkvm_mappings	= RB_ROOT_CACHED;
	pgt->mmu		= mmu;

	return 0;
}

void pkvm_host_reclaim_page(struct kvm *kvm, phys_addr_t ipa)
{
	struct kvm_pgtable *pgt = kvm->arch.mmu.pgt;
	struct pkvm_mapping *mapping = NULL;
	struct mm_struct *mm = kvm->mm;

	if (!kvm_vm_is_protected(kvm))
		return;

	write_lock(&kvm->mmu_lock);
	mapping = pkvm_mapping_iter_first(&pgt->pkvm_mappings, ipa, ipa + PAGE_SIZE - 1);
	if (mapping)
		pkvm_mapping_remove(mapping, &pgt->pkvm_mappings);
	write_unlock(&kvm->mmu_lock);

	if (WARN_ON(!mapping))
		return;

	account_locked_vm(mm, 1, false);
	pkvm_release_mapping(mapping, true);
	kfree(mapping);
}

static int __pkvm_pgtable_stage2_reclaim(struct kvm_pgtable *pgt, u64 start, u64 end)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	pkvm_handle_t handle = kvm->arch.pkvm.handle;
	struct pkvm_mapping *mapping;
	u64 nr_busy;
	int ret, notify_status;

retry:
	nr_busy = 0;
	for_each_mapping_in_range_safe(pgt, start, end, mapping) {
		ret = kvm_call_hyp_nvhe(__pkvm_reclaim_dying_guest,
					handle, mapping->gfn,
					(u64)mapping->nr_pages);
		if (ret == -EBUSY) {
			nr_busy++;
			continue;
		}
		if (WARN_ON(ret))
			continue;

		pkvm_release_mapping(mapping, true);
		account_locked_vm(kvm->mm, mapping->nr_pages, false);
		pkvm_mapping_remove(mapping, &pgt->pkvm_mappings);
		kfree(mapping);
	}

	notify_status = __pkvm_notify_guest_vm_avail_retry(kvm, FFA_VM_DESTRUCTION_MSG);
	if (nr_busy) {
		do {
			ret = kvm_call_hyp_nvhe(__pkvm_reclaim_dying_guest_ffa_resources, handle);
			WARN_ON(ret && ret != -EAGAIN);
			if (notify_status == -EINTR || notify_status == -EAGAIN)
				notify_status = __pkvm_notify_guest_vm_avail_retry(
						kvm, FFA_VM_DESTRUCTION_MSG);
			cond_resched();
		} while (ret == -EAGAIN);
		goto retry;
	}

	return 0;
}

static int __pkvm_pgtable_stage2_unshare(struct kvm_pgtable *pgt, u64 start, u64 end)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	pkvm_handle_t handle = kvm->arch.pkvm.handle;
	struct pkvm_mapping *mapping;
	int ret;

	for_each_mapping_in_range_safe(pgt, start, end, mapping) {
		ret = kvm_call_hyp_nvhe(__pkvm_host_unshare_guest, handle, mapping->gfn,
					(u64)mapping->nr_pages);
		if (WARN_ON(ret))
			return ret;
		pkvm_mapping_remove(mapping, &pgt->pkvm_mappings);
		kfree(mapping);
	}

	return 0;
}

s64 pkvm_pgtable_stage2_destroy_range(struct kvm_pgtable *pgt,
				      u64 addr, u64 size)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	pkvm_handle_t handle = kvm->arch.pkvm.handle;
	struct pkvm_mapping *mapping;

	if (!handle)
		return S64_MAX;

	if (pkvm_hyp_vm_is_created(kvm) && kvm->arch.pkvm.is_dying < PROTECTED_VM_DYING) {
		WARN_ON(kvm_call_hyp_nvhe(__pkvm_start_teardown_vm, handle));
		kvm->arch.pkvm.is_dying = PROTECTED_VM_DYING;
	}

	if (kvm_vm_is_protected(kvm))
		__pkvm_pgtable_stage2_reclaim(pgt, addr, addr + size);
	else
		__pkvm_pgtable_stage2_unshare(pgt, addr, addr + size);

	mapping = pkvm_mapping_iter_first(&pgt->pkvm_mappings, addr + size, U64_MAX);

	return mapping ? gfn_to_gpa(mapping->gfn) : S64_MAX;
}

void pkvm_pgtable_stage2_destroy_pgd(struct kvm_pgtable *pgt)
{
	/* Expected to be called after all pKVM mappings have been released. */
	WARN_ON_ONCE(!RB_EMPTY_ROOT(&pgt->pkvm_mappings.rb_root));
}

/*
 * Return:
 *  0		- Mapping successfully installed.
 *  -EAGAIN	- Mapping already exists due to a concurrent vCPU fault race.
 *  -E2BIG	- Mapping overlaps an existing smaller one.
 *  -EFAULT	- Mapping overlaps an existing poisoned address.
 *  < 0		- Other negative error code on invalid arguments or HVC failure.
 */
int pkvm_pgtable_stage2_map(struct kvm_pgtable *pgt, u64 addr, u64 size,
			    u64 phys, enum kvm_pgtable_prot prot,
			    void *mc, enum kvm_pgtable_walk_flags flags)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	struct pkvm_mapping *mapping = NULL;
	struct kvm_hyp_memcache *cache = mc;
	u64 gfn = addr >> PAGE_SHIFT;
	u64 pfn = phys >> PAGE_SHIFT;
	struct arm_smccc_res res;
	u64 end = addr + size;
	int ret;

	if (WARN_ON_ONCE(!PAGE_ALIGNED(addr)))
		return -EINVAL;

	if (WARN_ON_ONCE(size != PAGE_SIZE && size != PMD_SIZE))
		return -EINVAL;

	lockdep_assert_held_write(&kvm->mmu_lock);
	mapping = pkvm_mapping_iter_first(&pgt->pkvm_mappings, addr, end - 1);

	if (kvm_vm_is_protected(kvm)) {
		if (WARN_ON_ONCE(prot != KVM_PGTABLE_PROT_RWX))
			return -EINVAL;

		if (mapping && mapping->nr_pages == 1 && size > PAGE_SIZE)
			return -E2BIG;

		/*
		 * We either raced with another vCPU or the guest PTE
		 * has been poisoned by an erroneous host access.
		 */
		if (mapping) {
			ret = kvm_call_hyp_nvhe(__pkvm_vcpu_in_poison_fault);
			return ret ? -EFAULT : -EAGAIN;
		}

		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_host_donate_guest),
				  pfn, gfn, size / PAGE_SIZE, &res);
		WARN_ON(res.a0 != SMCCC_RET_SUCCESS);
		ret = res.a1;

		/* Warn if -E2BIG is overloaded */
		WARN_ON_ONCE(ret == -E2BIG);
	} else {

		/*
		 * We either raced with another vCPU or we're changing between
		 * page and block mappings. As per user_mem_abort(), same-size
		 * permission faults are handled in the relax_perms() path.
		 */
		if (mapping) {
			if (size == (mapping->nr_pages * PAGE_SIZE))
				return -EAGAIN;

			/*
			 * Remove _any_ pkvm_mapping overlapping with the range,
			 * bigger or smaller.
			 */
			ret = __pkvm_pgtable_stage2_unshare(pgt, addr, end);
			if (ret)
				return ret;

			mapping = NULL;
		}

		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_host_share_guest),
				  pfn, gfn, size / PAGE_SIZE, prot, &res);
		WARN_ON(res.a0 != SMCCC_RET_SUCCESS);
		ret = res.a1;
	}

	if (ret) {
		struct pkvm_hyp_req req;

		/*
		 * Pending pkvm_hyp_req in SMCCC. Releasing the write lock for
		 * the handling is fine: the vCPU will have to fault again to
		 * retry.
		 */
		if (smccc_to_pkvm_hyp_req(&req, &res)) {
			write_unlock(&kvm->mmu_lock);
			ret = pkvm_handle_hyp_req(&req, NULL, NULL);
			write_lock(&kvm->mmu_lock);

			return ret ?: -EAGAIN;
		}

		return ret;
	}

	swap(mapping, cache->mapping);
	mapping->gfn = gfn;
	mapping->pfn = pfn;
	mapping->nr_pages = size / PAGE_SIZE;
	mapping->nc = !!(prot & (KVM_PGTABLE_PROT_DEVICE | KVM_PGTABLE_PROT_NORMAL_NC));
	pkvm_mapping_insert(mapping, &pgt->pkvm_mappings);

	return ret;
}

int pkvm_pgtable_stage2_unmap(struct kvm_pgtable *pgt, u64 addr, u64 size)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);

	if (WARN_ON(kvm_vm_is_protected(kvm)))
		return -EPERM;

	lockdep_assert_held_write(&kvm->mmu_lock);

	return __pkvm_pgtable_stage2_unshare(pgt, addr, addr + size);
}

int pkvm_pgtable_stage2_wrprotect(struct kvm_pgtable *pgt, u64 addr, u64 size)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	pkvm_handle_t handle = kvm->arch.pkvm.handle;
	struct pkvm_mapping *mapping;
	int ret = 0;

	if (WARN_ON(kvm_vm_is_protected(kvm)))
		return -EPERM;

	lockdep_assert_held(&kvm->mmu_lock);
	for_each_mapping_in_range_safe(pgt, addr, addr + size, mapping) {
		ret = kvm_call_hyp_nvhe(__pkvm_host_wrprotect_guest, handle, mapping->gfn,
					(u64)mapping->nr_pages);
		if (WARN_ON(ret))
			break;
	}

	return ret;
}

int pkvm_pgtable_stage2_flush(struct kvm_pgtable *pgt, u64 addr, u64 size)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	struct pkvm_mapping *mapping;

	lockdep_assert_held(&kvm->mmu_lock);

	if (cpus_have_final_cap(ARM64_HAS_STAGE2_FWB))
		return 0;

	for_each_mapping_in_range_safe(pgt, addr, addr + size, mapping) {
		if (!mapping->nc)
			__clean_dcache_guest_page(pfn_to_kaddr(mapping->pfn),
						  PAGE_SIZE * mapping->nr_pages);
	}

	return 0;
}

bool pkvm_pgtable_stage2_test_clear_young(struct kvm_pgtable *pgt, u64 addr, u64 size, bool mkold)
{
	struct kvm *kvm = kvm_s2_mmu_to_kvm(pgt->mmu);
	pkvm_handle_t handle = kvm->arch.pkvm.handle;
	struct pkvm_mapping *mapping;
	bool young = false;

	if (WARN_ON(kvm_vm_is_protected(kvm)))
		return false;

	lockdep_assert_held(&kvm->mmu_lock);
	for_each_mapping_in_range_safe(pgt, addr, addr + size, mapping)
		young |= kvm_call_hyp_nvhe(__pkvm_host_test_clear_young_guest, handle, mapping->gfn,
					   (u64)mapping->nr_pages, mkold);

	return young;
}

int pkvm_pgtable_stage2_relax_perms(struct kvm_pgtable *pgt, u64 addr, enum kvm_pgtable_prot prot,
				    enum kvm_pgtable_walk_flags flags)
{
	if (WARN_ON(kvm_vm_is_protected(kvm_s2_mmu_to_kvm(pgt->mmu))))
		return -EPERM;

	return kvm_call_hyp_nvhe(__pkvm_host_relax_perms_guest, addr >> PAGE_SHIFT, prot);
}

void pkvm_pgtable_stage2_mkyoung(struct kvm_pgtable *pgt, u64 addr,
				 enum kvm_pgtable_walk_flags flags)
{
	if (WARN_ON(kvm_vm_is_protected(kvm_s2_mmu_to_kvm(pgt->mmu))))
		return;

	WARN_ON(kvm_call_hyp_nvhe(__pkvm_host_mkyoung_guest, addr >> PAGE_SHIFT));
}

void pkvm_pgtable_stage2_free_unlinked(struct kvm_pgtable_mm_ops *mm_ops,
				       struct kvm_pgtable_pte_ops *pte_ops, void *pgtable,
				       s8 level)
{
	WARN_ON_ONCE(1);
}

kvm_pte_t *pkvm_pgtable_stage2_create_unlinked(struct kvm_pgtable *pgt, u64 phys, s8 level,
					enum kvm_pgtable_prot prot, void *mc, bool force_pte)
{
	WARN_ON_ONCE(1);
	return NULL;
}

int pkvm_pgtable_stage2_split(struct kvm_pgtable *pgt, u64 addr, u64 size,
			      struct kvm_mmu_memory_cache *mc)
{
	WARN_ON_ONCE(1);
	return -EINVAL;
}

/*
 * Splitting is only expected on the back of a guest HVC, while
 * pkvm_pgtable_stage2_split() can be called with dirty logging.
 */
static int __pkvm_pgtable_stage2_split(struct kvm_vcpu *vcpu, phys_addr_t ipa, u64 size)
{
	struct kvm_hyp_memcache *mc = &vcpu->arch.stage2_mc;
	struct kvm_pgtable *pgt = vcpu->arch.hw_mmu->pgt;
	struct pkvm_mapping *mapping;
	struct arm_smccc_res res = { };
	struct kvm *kvm = vcpu->kvm;
	struct list_head spares;
	u64 nr_pages;
	int ret;

	if (WARN_ON(!kvm_vm_is_protected(kvm)))
		return -EINVAL;

	if (!IS_ALIGNED(ipa, PMD_SIZE) || size != PMD_SIZE)
		return -EINVAL;

	nr_pages = mc->nr_pages;
	ret = topup_hyp_memcache(mc, 1, 0);
	if (ret)
		return ret;
	nr_pages = mc->nr_pages - nr_pages;
	atomic64_add(nr_pages << PAGE_SHIFT, &kvm->stat.protected_hyp_mem);

	/* We already have 1 pin on the huge-page */
	nr_pages = (size / PAGE_SIZE) - 1;

	INIT_LIST_HEAD(&spares);
	ret = pkvm_mapping_alloc_spares(&spares, nr_pages);
	if (ret)
		return ret;

	write_lock(&kvm->mmu_lock);

	mapping = pkvm_mapping_iter_first(&pgt->pkvm_mappings, ipa, ipa + size - 1);
	if (!mapping) {
		ret = -EPERM;
		goto unlock_mmu;
	} else if (mapping->nr_pages == 1) {
		/* We've raced with another vCPU */
		ret = 0;
		goto unlock_mmu;
	} else if (mapping->nr_pages * PAGE_SIZE != PMD_SIZE) {
		ret = -EINVAL;
		goto unlock_mmu;
	}

	ret = folio_add_pins(page_folio(pfn_to_page(mapping->pfn)), nr_pages);
	if (ret)
		goto unlock_mmu;

	arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_host_split_guest),
			  gpa_to_gfn(ipa), size / PAGE_SIZE, &res);
	WARN_ON(res.a0 != SMCCC_RET_SUCCESS);
	ret = res.a1;
	if (ret) {
		for (int i = 0; i < nr_pages; i++)
			unpin_user_page(pfn_to_page(mapping->pfn + 1 + i));
		goto unlock_mmu;
	}

	pkvm_mapping_split(mapping, pgt, &spares);

unlock_mmu:
	write_unlock(&kvm->mmu_lock);
	pkvm_mapping_free_spares(&spares);

	/* Servicing a hyp request allocates, so it must run outside the mmu_lock. */
	if (ret && res.a1)
		ret = __pkvm_handle_smccc_req(&res, NULL);

	return ret;
}

/*
 * Forcefully reclaim a page from the guest, zeroing its contents and
 * poisoning the stage-2 pte so that pages can no longer be mapped at
 * the same IPA. The page remains pinned until the guest is destroyed.
 */
bool pkvm_force_reclaim_guest_page(phys_addr_t phys)
{
	int ret = kvm_call_hyp_nvhe(__pkvm_force_reclaim_guest_page, phys);

	return !ret || ret == -EAGAIN;
}

static int pkvm_hyp_req_handle_split(struct kvm_vcpu *vcpu, u64 gfn, u64 nr_pages)
{
	phys_addr_t addr = ALIGN_DOWN(gfn << PAGE_SHIFT, PMD_SIZE);
	phys_addr_t end = ALIGN((gfn + nr_pages) << PAGE_SHIFT, PMD_SIZE);

	while (addr < end) {
		int ret = __pkvm_pgtable_stage2_split(vcpu, addr, PMD_SIZE);

		if (ret)
			return ret;

		addr += PMD_SIZE;
	}

	return 0;
}

int pkvm_handle_hyp_req(struct pkvm_hyp_req *req, struct kvm_vcpu *vcpu, void *arg)
{
	unsigned long nr_pages;
	int ret = -EINVAL;
	gfp_t gfp;

	switch (req->type) {
	case PKVM_HYP_REQ_HYP_ALLOC:
		ret = pkvm_hyp_topup(PKVM_TOPUP_HYP_ALLOC, req->mem.nr_pages);
		break;
	case PKVM_HYP_REQ_HYP_ALLOC_SELFTEST:
		ret = pkvm_hyp_topup(PKVM_TOPUP_HYP_ALLOC_SELFTEST, req->mem.nr_pages);
		break;
	case PKVM_HYP_REQ_IOMMU_ALLOC:
		/* A vCPU asks for the pvIOMMU of its VM, not for the host pool. */
		if (vcpu) {
			ret = pkvm_iommu_guest_alloc_mc(&vcpu->arch.iommu_mc,
							req->mem.nr_pages << PAGE_SHIFT, 1);
			break;
		}
		gfp = arg ? *(gfp_t *)arg : GFP_KERNEL;
		ret = pkvm_hyp_topup_gfp(PKVM_TOPUP_HYP_IOMMU, 1,
					 req->mem.nr_pages << PAGE_SHIFT, gfp);
		break;
	case PKVM_HYP_REQ_SPLIT:
		if (WARN_ON_ONCE(!vcpu))
			break;

		ret = pkvm_hyp_req_handle_split(vcpu, req->split.gfn, req->split.nr_pages);
		break;
	case PKVM_HYP_REQ_MAP:
		ret = pkvm_mem_abort_range(vcpu, req->map.guest_ipa, req->map.size);
		break;
	case PKVM_HYP_REQ_VCPU_MEMCACHE:
		nr_pages = vcpu->arch.stage2_mc.nr_pages;
		ret = topup_hyp_memcache(&vcpu->arch.stage2_mc, req->mem.nr_pages, 0);
		nr_pages = vcpu->arch.stage2_mc.nr_pages - nr_pages;
		atomic64_add(nr_pages << PAGE_SHIFT, &vcpu->kvm->stat.protected_hyp_mem);
		break;
	case PKVM_HYP_REQ_MEM_HOST_S2:
		ret = pkvm_host_stage2_topup();
		break;
	}

	trace_kvm_handle_pkvm_hyp_req(req, ret);

	return ret;
}

int __pkvm_handle_smccc_req(struct arm_smccc_res *res, void *arg)
{
	struct pkvm_hyp_req req;

	if (smccc_to_pkvm_hyp_req(&req, res))
		return pkvm_handle_hyp_req(&req, NULL, arg);

	return res->a1;
}

int __pkvm_handle_vcpu_req(struct kvm_vcpu *vcpu)
{
	return pkvm_handle_hyp_req(&vcpu->arch.pkvm_hyp_req, vcpu, NULL) ?: 1;
}

#ifdef CONFIG_MODULES
static char early_pkvm_modules[COMMAND_LINE_SIZE] __initdata;

static int __init early_pkvm_modules_cfg(char *arg)
{
	/*
	 * Loading pKVM modules with kvm-arm.protected_modules is deprecated
	 * Use kvm-arm.protected_modules=<module1>,<module2>
	 */
	if (!arg)
		return -EINVAL;

	strscpy(early_pkvm_modules, arg, COMMAND_LINE_SIZE);

	return 0;
}
early_param("kvm-arm.protected_modules", early_pkvm_modules_cfg);

static void __init free_modprobe_argv(struct subprocess_info *info)
{
	kfree(info->argv);
}

static int __init init_modprobe(struct subprocess_info *info, struct cred *new)
{
	struct file *file = filp_open("/dev/kmsg", O_RDWR, 0);

	if (IS_ERR(file)) {
		pr_warn("Warning: unable to open /dev/kmsg, modprobe will be silent.\n");
		return 0;
	}

	init_dup(file);
	init_dup(file);
	init_dup(file);
	fput(file);

	return 0;
}

/*
 * Heavily inspired by request_module(). The latest couldn't be reused though as
 * the feature can be disabled depending on umh configuration. Here some
 * security is enforced by making sure this can be called only when pKVM is
 * enabled, not yet completely initialized.
 */
static int __init __pkvm_request_early_module(char *module_name,
					      char *module_path)
{
	char *modprobe_path = CONFIG_MODPROBE_PATH;
	struct subprocess_info *info;
	static char *envp[] = {
		"HOME=/",
		"TERM=linux",
		"PATH=/sbin:/usr/sbin:/bin:/usr/bin",
		NULL
	};
	static bool proc;
	char **argv;
	int idx = 0;

	if (!is_protected_kvm_enabled())
		return -EACCES;

	if (static_branch_likely(&kvm_protected_mode_initialized))
		return -EACCES;

	argv = kmalloc(sizeof(char *) * 7, GFP_KERNEL);
	if (!argv)
		return -ENOMEM;

	argv[idx++] = modprobe_path;
	argv[idx++] = "-q";
	if (*module_path != '\0') {
		argv[idx++] = "-d";
		argv[idx++] = module_path;
	}
	argv[idx++] = "--";
	argv[idx++] = module_name;
	argv[idx++] = NULL;

	info = call_usermodehelper_setup(modprobe_path, argv, envp, GFP_KERNEL,
					 init_modprobe, free_modprobe_argv, NULL);
	if (!info)
		goto err;

	/* Even with CONFIG_STATIC_USERMODEHELPER we really want this path */
	info->path = modprobe_path;

	if (!proc) {
		wait_for_initramfs();
		if (init_mount("proc", "/proc", "proc",
			       MS_SILENT | MS_NOEXEC | MS_NOSUID, NULL))
			pr_warn("Couldn't mount /proc, pKVM module parameters will be ignored\n");

		proc = true;
	}

	return call_usermodehelper_exec(info, UMH_WAIT_PROC | UMH_KILLABLE);
err:
	kfree(argv);

	return -ENOMEM;
}

static int __init pkvm_request_early_module(char *module_name, char *module_path)
{
	int err = __pkvm_request_early_module(module_name, module_path);

	if (!err)
		return 0;

	/* Already tried the default path */
	if (*module_path == '\0')
		return err;

	pr_info("loading %s from %s failed, fallback to the default path\n",
		module_name, module_path);

	return __pkvm_request_early_module(module_name, "");
}

static void pkvm_el2_mod_free(void);

int __init pkvm_load_early_modules(void)
{
	char *token, *buf = early_pkvm_modules;
	char *module_path = CONFIG_PKVM_MODULE_PATH;
	int err = 0;

	while (true) {
		token = strsep(&buf, ",");

		if (!token)
			break;

		if (*token) {
			err = pkvm_request_early_module(token, module_path);
			if (err) {
				pr_err("Failed to load pkvm module %s: %d\n",
				       token, err);
				goto out;
			}
		}

		if (buf)
			*(buf - 1) = ',';
	}

out:
	pkvm_el2_mod_free();

	return err;
}

static LIST_HEAD(pkvm_modules);

static void pkvm_el2_mod_add(struct pkvm_el2_module *mod)
{
	INIT_LIST_HEAD(&mod->node);
	list_add(&mod->node, &pkvm_modules);
}

static void pkvm_el2_mod_free(void)
{
	struct pkvm_el2_sym *sym, *tmp;
	struct pkvm_el2_module *mod;

	list_for_each_entry(mod, &pkvm_modules, node) {
		list_for_each_entry_safe(sym, tmp, &mod->ext_symbols, node) {
			list_del(&sym->node);
			kfree(sym->name);
			kfree(sym);
		}
	}
}

static struct module *pkvm_el2_mod_to_module(struct pkvm_el2_module *hyp_mod)
{
	struct mod_arch_specific *arch;

	arch = container_of(hyp_mod, struct mod_arch_specific, hyp);
	return container_of(arch, struct module, arch);
}

static struct pkvm_el2_module *pkvm_el2_mod_lookup_symbol(const char *name,
							  unsigned long *addr)
{
	struct pkvm_el2_module *hyp_mod;
	unsigned long __addr;

	list_for_each_entry(hyp_mod, &pkvm_modules, node) {
		struct module *mod = pkvm_el2_mod_to_module(hyp_mod);

		__addr = find_kallsyms_symbol_value(mod, name);
		if (!__addr)
			continue;

		*addr = __addr;
		return hyp_mod;
	}

	return NULL;
}

static bool within_pkvm_module_section(struct pkvm_module_section *section,
				       unsigned long addr)
{
	return (addr >= (unsigned long)section->start) &&
		(addr < (unsigned long)section->end);
}

static int pkvm_reloc_imported_symbol(struct pkvm_el2_module *importer,
				      struct pkvm_el2_module *exporter,
				      struct pkvm_el2_sym *sym,
				      unsigned long sym_addr)
{
	u32 insn = le32_to_cpu(*sym->rela_pos);
	unsigned long hyp_orig, hyp_dst;
	s64 offset;

	if (!within_pkvm_module_section(&importer->text,
					(unsigned long)sym->rela_pos)) {
		pr_warn("pKVM symbol %s not part of %s .text section\n",
			sym->name,
			pkvm_el2_mod_to_module(importer)->name);
		return -EINVAL;
	}

	if (!within_pkvm_module_section(&exporter->text, sym_addr)) {
		pr_warn("pKVM symbol %s not part of %s .text section\n",
			sym->name,
			pkvm_el2_mod_to_module(exporter)->name);
		return -EINVAL;
	}

	hyp_dst = __pkvm_el2_mod_va(exporter, (void *)sym_addr);
	hyp_orig = __pkvm_el2_mod_va(importer, (void *)sym->rela_pos);
	offset = (s64)hyp_dst - (s64)hyp_orig;

	/* imm26 is 2's complement and equals to offset / 4 */
	offset >>= 2;
	if (offset < -(s64)BIT(25) || offset >= (s64)BIT(25)) {
		pr_warn("pKVM symbol %s@0x%lx is too far to branch from 0x%lx [%s]\n",
			sym->name, hyp_dst, hyp_orig, pkvm_el2_mod_to_module(importer)->name);
		return -ERANGE;
	}

	insn = aarch64_insn_encode_immediate(AARCH64_INSN_IMM_26, insn, offset);

	return aarch64_insn_patch_text_nosync((void *)sym->rela_pos, insn);
}

static int pkvm_reloc_imported_symbols(struct pkvm_el2_module *importer)
{
	struct pkvm_el2_sym *sym;

	list_for_each_entry(sym, &importer->ext_symbols, node) {
		struct pkvm_el2_module *exporter;
		unsigned long addr;
		int ret;

		exporter = pkvm_el2_mod_lookup_symbol(sym->name, &addr);
		if (!exporter) {
			pr_warn("pKVM symbol %s not exported by any module\n", sym->name);
			return -EINVAL;
		}

		ret = pkvm_reloc_imported_symbol(importer, exporter, sym, addr);
		if (ret)
			return ret;
	}

	return 0;
}

struct pkvm_mod_sec_mapping {
	struct pkvm_module_section *sec;
	enum kvm_pgtable_prot prot;
};

static void pkvm_unmap_module_pages(void *kern_va, void *hyp_va, size_t size)
{
	size_t offset;
	u64 pfn;

	for (offset = 0; offset < size; offset += PAGE_SIZE) {
		pfn = vmalloc_to_pfn(kern_va + offset);
		kvm_call_hyp_nvhe(__pkvm_unmap_module_page, pfn,
				  hyp_va + offset);
	}
}

static void pkvm_unmap_module_sections(struct pkvm_mod_sec_mapping *secs_map, void *hyp_va_base, int nr_secs)
{
	size_t offset, size;
	void *start;
	int i;

	for (i = 0; i < nr_secs; i++) {
		start = secs_map[i].sec->start;
		size = secs_map[i].sec->end - start;
		offset = start - secs_map[0].sec->start;
		pkvm_unmap_module_pages(start, hyp_va_base + offset, size);
	}
}

static int pkvm_map_module_section(struct pkvm_mod_sec_mapping *sec_map, void *hyp_va)
{
	size_t offset, size = sec_map->sec->end - sec_map->sec->start;
	int ret;
	u64 pfn;

	for (offset = 0; offset < size; offset += PAGE_SIZE) {
		pfn = vmalloc_to_pfn(sec_map->sec->start + offset);
		ret = kvm_call_hyp_nvhe(__pkvm_map_module_page, pfn,
					hyp_va + offset, sec_map->prot);
		if (ret) {
			pkvm_unmap_module_pages(sec_map->sec->start, hyp_va, offset);
			return ret;
		}
	}

	return 0;
}

static int pkvm_map_module_sections(struct pkvm_mod_sec_mapping *secs_map,
				    void *hyp_va_base, int nr_secs)
{
	size_t offset;
	int i, ret;

	for (i = 0; i < nr_secs; i++) {
		offset = secs_map[i].sec->start - secs_map[0].sec->start;
		ret = pkvm_map_module_section(&secs_map[i], hyp_va_base + offset);
		if (ret) {
			pkvm_unmap_module_sections(secs_map, hyp_va_base, i);
			return ret;
		}
	}

	return 0;
}

static int __pkvm_cmp_mod_sec(const void *p1, const void *p2)
{
	struct pkvm_mod_sec_mapping const *s1 = p1;
	struct pkvm_mod_sec_mapping const *s2 = p2;

	return s1->sec->start < s2->sec->start ? -1 : s1->sec->start > s2->sec->start;
}

static void *pkvm_map_module_struct(struct pkvm_el2_module *mod)
{
	void *addr = (void *)__get_free_page(GFP_KERNEL);

	if (!addr)
		return NULL;

	if (kvm_share_hyp(addr, addr + PAGE_SIZE)) {
		free_page((unsigned long)addr);
		return NULL;
	}

	/*
	 * pkvm_el2_module being stored in vmalloc we can't guarantee a
	 * linear map for the hypervisor to rely on. Copy the struct instead.
	 */
	memcpy(addr, mod, sizeof(*mod));

	return addr;
}

static void pkvm_unmap_module_struct(void *addr)
{
	kvm_unshare_hyp(addr, addr + PAGE_SIZE);
	free_page((unsigned long)addr);
}

static void pkvm_module_kmemleak(struct module *this,
				 struct pkvm_mod_sec_mapping *sec_map,
				 int nr_sections)
{
	void *start, *end;
	int i;

	if (!this)
		return;

	/*
	 * The module loader already removes read-only sections from kmemleak
	 * scanned objects. However, few hyp sections are installed into
	 * MOD_DATA. Skip those sections before they are made inaccessible from
	 * the host.
	 */

	start = this->mem[MOD_DATA].base;
	end = start + this->mem[MOD_DATA].size;

	for (i = 0; i < nr_sections; i++, sec_map++) {
		if (sec_map->sec->start < start || sec_map->sec->start >= end)
			continue;

		kmemleak_scan_area(start, sec_map->sec->start - start, GFP_KERNEL);
		start = sec_map->sec->end;
	}

	kmemleak_scan_area(start, end - start, GFP_KERNEL);
}

#define PKVM_EL2_MOD_DIRECT_RANGE	SZ_128M

static unsigned long mod_direct_kern_base;
static unsigned long mod_direct_hyp_base;

static bool __pkvm_el2_mod_in_mod_direct(unsigned long addr)
{
	return mod_direct_hyp_base &&
	       addr >= mod_direct_hyp_base &&
	       addr < mod_direct_hyp_base + PKVM_EL2_MOD_DIRECT_RANGE;
}

bool pkvm_el2_mod_in_mod_direct(struct pkvm_el2_module *mod)
{
	return __pkvm_el2_mod_in_mod_direct((unsigned long)mod->hyp_va);
}

unsigned long pkvm_el2_mod_kern_va(unsigned long addr)
{
	struct pkvm_el2_module *mod;

	/* Fast lookup into the direct range */
	if (__pkvm_el2_mod_in_mod_direct(addr))
		return mod_direct_kern_base + (addr - mod_direct_hyp_base);

	list_for_each_entry(mod, &pkvm_modules, node) {
		unsigned long hyp_va = (unsigned long)mod->hyp_va;
		size_t len = (unsigned long)mod->sections.end -
				 (unsigned long)mod->sections.start;

		if (addr >= hyp_va && addr < (hyp_va + len))
			return (unsigned long)mod->sections.start +
				(addr - hyp_va);
	}

	return 0;
}

static void *pkvm_el2_mod_alloc_hyp_va(size_t size)
{
	struct arm_smccc_res res;

	arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_alloc_module_va), size >> PAGE_SHIFT, &res);
	if (res.a0 != SMCCC_RET_SUCCESS || !res.a1)
		return NULL;

	return (void *)res.a1;
}

static __ref void *pkvm_el2_mod_alloc_mod_direct(unsigned long start, unsigned long end)
{
	if (mod_direct_hyp_base)
		goto alloc;

	mod_direct_kern_base = module_direct_base ?: module_plt_base;
	if (WARN_ON(!mod_direct_kern_base))
		return NULL;

	mod_direct_hyp_base = (unsigned long)pkvm_el2_mod_alloc_hyp_va(PKVM_EL2_MOD_DIRECT_RANGE);
	if (!mod_direct_hyp_base) {
		mod_direct_kern_base = 0;
		return NULL;
	}

alloc:
	if (start < mod_direct_kern_base ||
		end > mod_direct_kern_base + PKVM_EL2_MOD_DIRECT_RANGE)
		return NULL;

	return (void *)(mod_direct_hyp_base + (start - mod_direct_kern_base));
}

static void *pkvm_el2_mod_alloc_va(unsigned long start, unsigned long end)
{
	void *hyp_va;

	hyp_va = pkvm_el2_mod_alloc_mod_direct(start, end);

	return hyp_va ?: pkvm_el2_mod_alloc_hyp_va(end - start);
}

int __pkvm_load_el2_module(struct module *this)
{
	struct pkvm_el2_module *mod = &this->arch.hyp;
	struct pkvm_mod_sec_mapping secs_map[] = {
		{ &mod->text, KVM_PGTABLE_PROT_R | KVM_PGTABLE_PROT_X },
		{ &mod->bss, KVM_PGTABLE_PROT_R | KVM_PGTABLE_PROT_W },
		{ &mod->rodata, KVM_PGTABLE_PROT_R },
		{ &mod->event_ids, KVM_PGTABLE_PROT_R },
		{ &mod->patchable_function_entries, KVM_PGTABLE_PROT_R },
		{ &mod->data, KVM_PGTABLE_PROT_R | KVM_PGTABLE_PROT_W },
	};
	void *start, *end, *hyp_va, *mod_remap;
	kvm_nvhe_reloc_t *endrel;
	size_t size;
	int ret, i, secs_first;

	/* The pKVM hyp only allows loading before it is fully initialized */
	if (!is_protected_kvm_enabled() || is_pkvm_initialized())
		return -EOPNOTSUPP;

	for (i = 0; i < ARRAY_SIZE(secs_map); i++) {
		if (!PAGE_ALIGNED(secs_map[i].sec->start)) {
			kvm_err("EL2 sections are not page-aligned\n");
			return -EINVAL;
		}
	}

	if (!try_module_get(this)) {
		kvm_err("Kernel module has been unloaded\n");
		return -ENODEV;
	}

	/* Missing or empty module sections are placed first */
	sort(secs_map, ARRAY_SIZE(secs_map), sizeof(secs_map[0]), __pkvm_cmp_mod_sec, NULL);
	for (secs_first = 0; secs_first < ARRAY_SIZE(secs_map); secs_first++) {
		start = secs_map[secs_first].sec->start;
		if (start)
			break;
	}
	end = secs_map[ARRAY_SIZE(secs_map) - 1].sec->end;
	size = end - start;

	mod->sections.start = start;
	mod->sections.end = end;

	hyp_va = pkvm_el2_mod_alloc_va((unsigned long)start, (unsigned long)end);
	if (!hyp_va) {
		kvm_err("Failed to allocate hypervisor VA space for EL2 module\n");
		module_put(this);
		return -ENOMEM;
	}
	mod->hyp_va = hyp_va;

	mod->sections.start = start;
	mod->sections.end = end;

	endrel = (void *)mod->relocs + mod->nr_relocs * sizeof(*endrel);
	kvm_apply_hyp_module_relocations(mod, mod->relocs, endrel);

	ret = pkvm_reloc_imported_symbols(mod);
	if (ret)
		return ret;

	/*
	 * The relocations were written through the EL1 mapping; make them
	 * visible to instruction fetch at EL2 before the module init runs.
	 */
	sync_icache_aliases((unsigned long)mod->text.start,
			    (unsigned long)mod->text.end);

	pkvm_module_kmemleak(this, secs_map, ARRAY_SIZE(secs_map));

	ret = hyp_trace_init_mod_events(mod);
	if (ret)
		kvm_err("Failed to init module events: %d\n", ret);

	mod_remap = pkvm_map_module_struct(mod);
	if (!mod_remap) {
		module_put(this);
		return -ENOMEM;
	}

	ret = pkvm_map_module_sections(secs_map + secs_first, hyp_va,
				       ARRAY_SIZE(secs_map) - secs_first);
	if (ret) {
		kvm_err("Failed to map EL2 module page: %d\n", ret);
		pkvm_unmap_module_struct(mod_remap);
		module_put(this);
		return ret;
	}

	pkvm_el2_mod_add(mod);

	ret = kvm_call_hyp_nvhe(__pkvm_init_module, mod_remap);
	pkvm_unmap_module_struct(mod_remap);
	if (ret) {
		kvm_err("Failed to init EL2 module: %d\n", ret);
		list_del(&mod->node);
		pkvm_unmap_module_sections(secs_map + secs_first, hyp_va,
					   ARRAY_SIZE(secs_map) - secs_first);
		module_put(this);
		return ret;
	}

	return 0;
}
EXPORT_SYMBOL(__pkvm_load_el2_module);

int __pkvm_register_el2_call(unsigned long hfn_hyp_va)
{
	return kvm_call_hyp_nvhe(__pkvm_register_hcall, hfn_hyp_va);
}
EXPORT_SYMBOL(__pkvm_register_el2_call);

void pkvm_el2_mod_frob_sections(Elf_Ehdr *ehdr, Elf_Shdr *sechdrs, char *secstrings)
{
#ifdef CONFIG_PKVM_FTRACE
	int i;

	for (i = 0; i < ehdr->e_shnum; i++) {
		if (!strcmp(secstrings + sechdrs[i].sh_name, ".hyp.text")) {
			Elf_Shdr *hyp_text = sechdrs + i;

			/* .hyp.text.ftrace_tramp pollutes .hyp.text flags */
			hyp_text->sh_flags = SHF_EXECINSTR | SHF_ALLOC;
			break;
		}
	}
#endif
}
#endif /* CONFIG_MODULES */

static int early_ffa_unmap_on_lend_cfg(char *arg)
{
	kvm_nvhe_sym(__pkvm_ffa_unmap_on_lend) = 1;
	return 0;
}
early_param("kvm-arm.ffa-unmap-on-lend", early_ffa_unmap_on_lend_cfg);

static int __pkvm_donate_resource(struct resource *r)
{
	if (!PAGE_ALIGNED(resource_size(r)) || !PAGE_ALIGNED(r->start))
		return -EINVAL;

	return kvm_call_hyp_nvhe(__pkvm_device_hyp_assign_mmio,
				 __phys_to_pfn(r->start),
				 resource_size(r) >> PAGE_SHIFT);

}

static int __pkvm_reclaim_resource(struct resource *r)
{
	if (!PAGE_ALIGNED(resource_size(r)) || !PAGE_ALIGNED(r->start))
		return -EINVAL;

	return kvm_call_hyp_nvhe(__pkvm_device_reclaim_mmio,
				 __phys_to_pfn(r->start),
				 resource_size(r) >> PAGE_SHIFT);
}

static int __pkvm_arch_assign_device(struct device *dev, void *data)
{
	struct device **last = data;
	struct platform_device *pdev;
	struct resource *r;
	int index = 0;
	int ret = 0;

	if (last)
		*last = dev;

	if (!dev_is_platform(dev))
		return -EOPNOTSUPP;

	pdev = to_platform_device(dev);

	while ((r = platform_get_resource(pdev, IORESOURCE_MEM, index))) {
		ret = __pkvm_donate_resource(r);
		if (ret)
			break;
		index++;
	}

	/* Only the resources before index were donated by this call. */
	if (ret) {
		while (index--) {
			r = platform_get_resource(pdev, IORESOURCE_MEM, index);
			__pkvm_reclaim_resource(r);
		}
	}
	return ret;
}

static int __pkvm_arch_reclaim_device(struct device *dev, void *data)
{
	struct platform_device *pdev;
	struct resource *r;
	int index = 0;

	/* Rollback of a failed group assign: stop at the device that failed. */
	if (dev == data)
		return 1;

	if (!dev_is_platform(dev))
		return 0;

	pdev = to_platform_device(dev);

	while ((r = platform_get_resource(pdev, IORESOURCE_MEM, index++)))
		__pkvm_reclaim_resource(r);

	return 0;
}

int kvm_arch_assign_device(struct device *dev)
{
	if (!is_protected_kvm_enabled())
		return 0;

	return __pkvm_arch_assign_device(dev, NULL);
}

int kvm_arch_assign_group(struct iommu_group *group)
{
	struct device *last = NULL;
	int ret;

	if (!is_protected_kvm_enabled())
		return 0;

	ret = iommu_group_for_each_dev(group, &last, __pkvm_arch_assign_device);

	if (ret)
		iommu_group_for_each_dev(group, last, __pkvm_arch_reclaim_device);

	return ret;
}

void kvm_arch_reclaim_device(struct device *dev)
{
	if (!is_protected_kvm_enabled())
		return;

	__pkvm_arch_reclaim_device(dev, NULL);
}

void kvm_arch_reclaim_group(struct iommu_group *group)
{
	if (!is_protected_kvm_enabled())
		return;

	iommu_group_for_each_dev(group, NULL, __pkvm_arch_reclaim_device);
}
