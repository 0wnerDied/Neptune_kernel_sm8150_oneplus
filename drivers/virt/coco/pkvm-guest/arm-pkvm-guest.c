// SPDX-License-Identifier: GPL-2.0-only
/*
 * Support for the hypercall interface exposed to protected guests by
 * pKVM.
 *
 * Author: Will Deacon <will@kernel.org>
 * Copyright (C) 2024 Google LLC
 */

#include <linux/arm-smccc.h>
#include <linux/array_size.h>
#include <linux/cacheflush.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mem_encrypt.h>
#include <linux/memblock.h>
#include <linux/memory.h>
#include <linux/mm.h>
#include <linux/pgtable.h>
#include <linux/string.h>
#include <linux/virtio_balloon.h>

#include <asm/hypervisor.h>

static size_t __ro_after_init pkvm_granule;
static bool __ro_after_init pkvm_func_range;
DEFINE_STATIC_KEY_FALSE_RO(pkvm_guest);

static int arm_smccc_do_range(u32 func_id, phys_addr_t phys, size_t size)
{
	size_t nr_granules;

	if (!IS_ALIGNED(phys | size, pkvm_granule))
		return -EINVAL;

	for (nr_granules = size / pkvm_granule; nr_granules; ) {
		struct arm_smccc_res res;
		size_t done = 1;

		arm_smccc_1_1_invoke(func_id, phys, pkvm_func_range ? nr_granules : 0, 0, &res);
		if (res.a0 != SMCCC_RET_SUCCESS)
			return -EPERM;
		if (pkvm_func_range)
			done = res.a1;

		phys += done * pkvm_granule;
		nr_granules -= done;
	}

	return 0;
}

static int pkvm_set_memory_encrypted(unsigned long addr, int numpages)
{
	return arm_smccc_do_range(ARM_SMCCC_VENDOR_HYP_KVM_MEM_UNSHARE_FUNC_ID,
				  virt_to_phys((void *)addr),
				  numpages * PAGE_SIZE);
}

static int pkvm_set_memory_decrypted(unsigned long addr, int numpages)
{
	size_t size = numpages * PAGE_SIZE;

	/*
	 * The host can read the pages as soon as they are shared, possibly
	 * through a Non-cacheable mapping. No caller relies on their contents.
	 */
	memset((void *)addr, 0, size);
	dcache_clean_poc(addr, addr + size);

	return arm_smccc_do_range(ARM_SMCCC_VENDOR_HYP_KVM_MEM_SHARE_FUNC_ID,
				  virt_to_phys((void *)addr), size);
}

static const struct arm64_mem_crypt_ops pkvm_crypt_ops = {
	.encrypt	= pkvm_set_memory_encrypted,
	.decrypt	= pkvm_set_memory_decrypted,
};

static int mmio_guard_ioremap_hook(phys_addr_t phys, size_t size,
				   pgprot_t *prot)
{
	u32 func_id = pkvm_func_range ? ARM_SMCCC_VENDOR_HYP_KVM_MMIO_RGUARD_MAP_FUNC_ID :
					ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_MAP_FUNC_ID;
	phys_addr_t end;
	pteval_t protval = pgprot_val(*prot);

	/*
	 * We only expect MMIO emulation for regions mapped with device
	 * attributes.
	 */
	if (protval != PROT_DEVICE_nGnRE && protval != PROT_DEVICE_nGnRnE)
		return 0;

	/*
	 * It is fine to overshoot MMIO_GUARD requests. Its sole purpose is to
	 * indicate to the hypervisor where the MMIO regions are and we have
	 * validated the alignment of the memory regions beforehand.
	 */
	end = ALIGN(phys + size, max(pkvm_granule, PAGE_SIZE));
	phys = ALIGN_DOWN(phys, max(pkvm_granule, PAGE_SIZE));

	if (arm_smccc_do_range(func_id, phys, end - phys))
		pr_warn_once("MMIO guard map failed, not enrolled?\n");
	return 0;
}

/*
 * Return true if the MMIO_GUARD service is available and if overshooting is
 * safe, which it is if the memory regions are aligned with pkvm_granule.
 */
static bool __init mmio_guard_available(void)
{
	struct memblock_region *region;
	phys_addr_t prev_end = 0;

	if (!kvm_arm_hyp_service_available(ARM_SMCCC_KVM_FUNC_MMIO_GUARD_MAP))
		return false;

	if (pkvm_granule <= PAGE_SIZE)
		return true;

	if (IS_ENABLED(CONFIG_MEMORY_HOTPLUG) &&
	    pkvm_granule > memory_block_size_bytes())
		return false;

	for_each_mem_region(region) {
		if (prev_end == region->base)
			goto contiguous;

		if (!IS_ALIGNED(prev_end | region->base, pkvm_granule))
			return false;

contiguous:
		prev_end = region->base + region->size;
	}

	return IS_ALIGNED(prev_end, pkvm_granule);
}

#ifdef CONFIG_VIRTIO_BALLOON_HYP_OPS

static bool mem_relinquish_available;

static bool pkvm_page_relinquish_disallowed(void)
{
	return WARN_ON(mem_relinquish_available && (pkvm_granule > PAGE_SIZE));
}

static void pkvm_page_relinquish(struct page *page, unsigned int nr)
{
	phys_addr_t phys, end;
	u32 func_id = ARM_SMCCC_VENDOR_HYP_KVM_MEM_RELINQUISH_FUNC_ID;

	if (!mem_relinquish_available)
		return;

	phys = page_to_phys(page);
	end = phys + PAGE_SIZE * nr;

	while (phys < end) {
		struct arm_smccc_res res;

		arm_smccc_1_1_invoke(func_id, phys, 0, 0, &res);
		BUG_ON(res.a0 != SMCCC_RET_SUCCESS);

		phys += pkvm_granule;
	}
}

static struct virtio_balloon_hyp_ops pkvm_virtio_balloon_hyp_ops = {
	.page_relinquish_disallowed = pkvm_page_relinquish_disallowed,
	.page_relinquish = pkvm_page_relinquish
};

#endif

void __init pkvm_init_hyp_services(void)
{
	struct arm_smccc_res res;

	if (!kvm_arm_hyp_service_available(ARM_SMCCC_KVM_FUNC_HYP_MEMINFO))
		return;

	arm_smccc_1_1_invoke(ARM_SMCCC_VENDOR_HYP_KVM_HYP_MEMINFO_FUNC_ID,
			     0, 0, 0, &res);
	if ((long)res.a0 <= 0)
		return;

	pkvm_granule = res.a0;
	pkvm_func_range = !!res.a1;
	if (pkvm_granule > PAGE_SIZE)
		pr_info("pKVM: sharing memory in %zu-byte granules\n", pkvm_granule);

	if (kvm_arm_hyp_service_available(ARM_SMCCC_KVM_FUNC_MEM_SHARE) &&
	    kvm_arm_hyp_service_available(ARM_SMCCC_KVM_FUNC_MEM_UNSHARE)) {
		arm64_mem_crypt_ops_register(&pkvm_crypt_ops);
		static_branch_enable(&pkvm_guest);
	}

	if (mmio_guard_available())
		arm64_ioremap_prot_hook_register(&mmio_guard_ioremap_hook);

#ifdef CONFIG_VIRTIO_BALLOON_HYP_OPS
	virtio_balloon_hyp_ops = &pkvm_virtio_balloon_hyp_ops;
	if (kvm_arm_hyp_service_available(ARM_SMCCC_KVM_FUNC_MEM_RELINQUISH))
		mem_relinquish_available = true;
#endif
}
