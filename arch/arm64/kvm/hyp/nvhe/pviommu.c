// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2024 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */

#include <kvm/arm_hypercalls.h>

#include <nvhe/alloc.h>
#include <nvhe/iommu.h>
#include <nvhe/mem_protect.h>
#include <nvhe/pkvm.h>
#include <nvhe/pviommu.h>
#include <nvhe/pviommu-host.h>

struct pviommu_guest_domain {
	pkvm_handle_t		id;
	struct list_head	list;
	bool			allocated;
};

static DEFINE_HYP_SPINLOCK(pviommu_guest_domain_lock);

#define KVM_IOMMU_MAX_GUEST_DOMAINS		(KVM_IOMMU_MAX_DOMAINS >> 1)
static unsigned long guest_domains[KVM_IOMMU_MAX_GUEST_DOMAINS / BITS_PER_LONG];

/*
 * Guests doens't have separate domain space as the host, but they share the upper half
 * of the domain ids, so they would ask for a domain and get a domain id as a return.
 * This is a rare operation for guests, so bruteforcing the domain space should be fine
 * for now, however we can improve this by having a hint for last allocated domain_id or
 * use a pseudo-random number.
 */
static int pkvm_guest_iommu_alloc_id(void)
{
	int i;

	for (i = 0 ; i < ARRAY_SIZE(guest_domains) ; ++i) {
		if (guest_domains[i] != ~0UL) {
			int domain_off = ffz(guest_domains[i]);

			guest_domains[i] |= (1UL << domain_off);
			return domain_off + i * BITS_PER_LONG +
			       (KVM_IOMMU_MAX_DOMAINS >> 1);
		}
	}

	return -EBUSY;
}

static void pkvm_guest_iommu_free_id(int domain_id)
{
	domain_id -= (KVM_IOMMU_MAX_DOMAINS >> 1);
	if (WARN_ON(domain_id < 0) || (domain_id >= KVM_IOMMU_MAX_GUEST_DOMAINS))
		return;

	guest_domains[domain_id / BITS_PER_LONG] &= ~(1UL << (domain_id % BITS_PER_LONG));
}

/* Find a domain ID that was handed out to this VM by alloc_domain(). */
static struct pviommu_guest_domain *pkvm_guest_iommu_find_domain(struct pkvm_hyp_vm *vm,
								 u64 domain_id)
{
	struct pviommu_guest_domain *guest_domain;

	hyp_assert_lock_held(&pviommu_guest_domain_lock);

	list_for_each_entry(guest_domain, &vm->domains, list) {
		if (guest_domain->id == domain_id)
			return guest_domain;
	}

	return NULL;
}

/*
 * A domain ID from a guest is in the half of the ID space that guests use.
 * To be checked before the ID is narrowed to pkvm_handle_t.
 */
static bool pkvm_guest_iommu_domain_id_valid(u64 domain_id)
{
	return domain_id >= KVM_IOMMU_MAX_HOST_DOMAINS &&
	       domain_id < KVM_IOMMU_MAX_DOMAINS;
}

static bool pkvm_guest_iommu_map(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	smccc_set_retval(&hyp_vcpu->vcpu, SMCCC_RET_NOT_SUPPORTED, 0, 0, 0);
	return true;
}

static bool pkvm_guest_iommu_unmap(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	smccc_set_retval(&hyp_vcpu->vcpu, SMCCC_RET_NOT_SUPPORTED, 0, 0, 0);
	return true;
}

/*
 * Go back to the host to serve the memory request that the IOMMU code recorded
 * for this vCPU and repeat the HVC. Returns false if there is no request.
 */
static bool pkvm_pviommu_hyp_req(struct pkvm_hyp_vcpu *hyp_vcpu, u64 *exit_code)
{
	if (hyp_vcpu->host_vcpu->arch.pkvm_hyp_req.type == PKVM_HYP_NO_REQ)
		return false;

	write_sysreg_el2(read_sysreg_el2(SYS_ELR) - 4, SYS_ELR);
	*exit_code = ARM_EXCEPTION_PKVM_HYP_REQ;
	return true;
}

static bool pkvm_guest_iommu_attach_dev(struct pkvm_hyp_vcpu *hyp_vcpu, u64 *exit_code)
{
	int ret;
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u64 iommu_id = smccc_get_arg2(vcpu);
	u64 sid = smccc_get_arg3(vcpu);
	u64 pasid = smccc_get_arg4(vcpu);
	u64 domain_id = smccc_get_arg5(vcpu);
	u64 pasid_bits = smccc_get_arg6(vcpu);
	struct pviommu_guest_domain *guest_domain;
	struct pviommu_route route;
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	if (!pkvm_guest_iommu_domain_id_valid(domain_id)) {
		ret = -EINVAL;
		goto out_ret;
	}

	ret = pkvm_pviommu_get_route(vm, iommu_id, sid, &route);
	if (ret)
		goto out_ret;
	iommu_id = route.iommu;
	sid = route.sid;

	hyp_spin_lock(&pviommu_guest_domain_lock);
	guest_domain = pkvm_guest_iommu_find_domain(vm, domain_id);
	if (!guest_domain) {
		ret = -EINVAL;
		goto out_unlock;
	}

	/*
	 * The domain is allocated on the first attach as alloc_domain() has no
	 * IOMMU to allocate it from.
	 */
	if (!guest_domain->allocated) {
		ret = pkvm_iommu_alloc_domain(pviommu_drv_id, iommu_id, domain_id,
					      KVM_IOMMU_DOMAIN_ANY_TYPE);
		if (ret)
			goto out_unlock;
	}

	ret = pkvm_iommu_attach_dev(iommu_id, domain_id, sid, pasid, pasid_bits, 0);
	if (ret) {
		/* The free fails when another vCPU uses the domain, which then stays. */
		if (!guest_domain->allocated && pkvm_iommu_free_domain(domain_id))
			guest_domain->allocated = true;
		goto out_unlock;
	}
	guest_domain->allocated = true;

out_unlock:
	hyp_spin_unlock(&pviommu_guest_domain_lock);
	if (ret == -ENOMEM && pkvm_pviommu_hyp_req(hyp_vcpu, exit_code))
		return false;
out_ret:
	smccc_set_retval(vcpu, ret ?  SMCCC_RET_INVALID_PARAMETER : SMCCC_RET_SUCCESS,
			 0, 0, 0);
	return true;
}

static bool pkvm_guest_iommu_detach_dev(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	int ret;
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u64 iommu_id = smccc_get_arg2(vcpu);
	u64 sid = smccc_get_arg3(vcpu);
	u64 pasid = smccc_get_arg4(vcpu);
	u64 domain_id = smccc_get_arg5(vcpu);
	struct pviommu_route route;
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	/* MBZ */
	if (smccc_get_arg6(vcpu) || !pkvm_guest_iommu_domain_id_valid(domain_id)) {
		ret = -EINVAL;
		goto out_ret;
	}

	ret = pkvm_pviommu_get_route(vm, iommu_id, sid, &route);
	if (ret)
		goto out_ret;
	iommu_id = route.iommu;
	sid = route.sid;

	ret = pkvm_iommu_detach_dev(iommu_id, domain_id, sid, pasid);

out_ret:
	smccc_set_retval(vcpu, ret ?  SMCCC_RET_INVALID_PARAMETER : SMCCC_RET_SUCCESS,
			 0, 0, 0);
	return true;
}

static bool pkvm_guest_iommu_alloc_domain(struct pkvm_hyp_vcpu *hyp_vcpu, u64 *exit_code)
{
	int domain_id = 0;
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	struct pviommu_guest_domain *guest_domain;
	struct pkvm_hyp_req *req;
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	/* MBZ */
	if (smccc_get_arg2(vcpu) || smccc_get_arg3(vcpu) || smccc_get_arg4(vcpu) ||
	    smccc_get_arg5(vcpu) || smccc_get_arg6(vcpu))
		goto out_ret;

	guest_domain = hyp_alloc(sizeof(*guest_domain));
	if (!guest_domain) {
		/* The host can only fix -ENOMEM, with a top-up. */
		if (hyp_alloc_errno() != -ENOMEM)
			goto out_ret;
		req = &hyp_vcpu->host_vcpu->arch.pkvm_hyp_req;
		req->type = PKVM_HYP_REQ_HYP_ALLOC;
		req->mem.nr_pages = hyp_alloc_topup_needed();
		if (pkvm_pviommu_hyp_req(hyp_vcpu, exit_code))
			return false;
		smccc_set_retval(vcpu, SMCCC_RET_INVALID_PARAMETER, 0, 0, 0);
		return true;
	}

	hyp_spin_lock(&pviommu_guest_domain_lock);
	domain_id = pkvm_guest_iommu_alloc_id();
	if (domain_id < 0)
		goto out_unlock;

	/*
	 * Starting from Android17-6.18 the IOMMU requires an IOMMU to alloc the domain,
	 * which is different from the HVC interface for pvIOMMU, so we defer domain alloction
	 * till the attach call.
	 */

	guest_domain->id = domain_id;
	list_add_tail(&guest_domain->list, &vm->domains);
	hyp_spin_unlock(&pviommu_guest_domain_lock);
	smccc_set_retval(vcpu, SMCCC_RET_SUCCESS, domain_id, 0, 0);
	return true;

out_unlock:
	hyp_spin_unlock(&pviommu_guest_domain_lock);
	hyp_free(guest_domain);
out_ret:
	smccc_set_retval(vcpu, SMCCC_RET_INVALID_PARAMETER, 0, 0, 0);
	return true;
}

static bool pkvm_guest_iommu_free_domain(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	int ret = 0;
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u64 domain_id = smccc_get_arg2(vcpu);
	struct pviommu_guest_domain *guest_domain;
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	if (smccc_get_arg3(vcpu) || smccc_get_arg4(vcpu) || smccc_get_arg5(vcpu) ||
	    smccc_get_arg6(vcpu) || !pkvm_guest_iommu_domain_id_valid(domain_id)) {
		ret = -EINVAL;
		goto out_ret;
	}

	hyp_spin_lock(&pviommu_guest_domain_lock);
	guest_domain = pkvm_guest_iommu_find_domain(vm, domain_id);
	if (!guest_domain) {
		ret = -EINVAL;
		goto out_unlock;
	}

	if (guest_domain->allocated) {
		ret = pkvm_iommu_free_domain(domain_id);
		if (ret)
			goto out_unlock;
	}

	pkvm_guest_iommu_free_id(domain_id);
	list_del(&guest_domain->list);
	hyp_free(guest_domain);

out_unlock:
	hyp_spin_unlock(&pviommu_guest_domain_lock);

out_ret:
	smccc_set_retval(vcpu, ret ?  SMCCC_RET_INVALID_PARAMETER : SMCCC_RET_SUCCESS,
			 0, 0, 0);
	return true;
}

bool kvm_handle_pviommu_hvc(struct kvm_vcpu *vcpu, u64 *exit_code)
{
	u64 iommu_op = smccc_get_arg1(vcpu);
	struct pkvm_hyp_vcpu *hyp_vcpu = container_of(vcpu, struct pkvm_hyp_vcpu, vcpu);
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	/*
	 * Eagerly fill the vm iommu pool to avoid deadlocks from donation path while
	 * doing IOMMU operations.
	 */
	refill_hyp_pool(&vm->iommu_pool, &hyp_vcpu->host_vcpu->arch.iommu_mc);
	/* Set again by the IOMMU code when it needs memory from the host. */
	hyp_vcpu->host_vcpu->arch.pkvm_hyp_req.type = PKVM_HYP_NO_REQ;
	switch (iommu_op) {
	case KVM_PVIOMMU_OP_ALLOC_DOMAIN:
		return pkvm_guest_iommu_alloc_domain(hyp_vcpu, exit_code);
	case KVM_PVIOMMU_OP_FREE_DOMAIN:
		return pkvm_guest_iommu_free_domain(hyp_vcpu);
	case KVM_PVIOMMU_OP_ATTACH_DEV:
		return pkvm_guest_iommu_attach_dev(hyp_vcpu, exit_code);
	case KVM_PVIOMMU_OP_DETACH_DEV:
		return pkvm_guest_iommu_detach_dev(hyp_vcpu);
	case KVM_PVIOMMU_OP_MAP_PAGES:
		return pkvm_guest_iommu_map(hyp_vcpu);
	case KVM_PVIOMMU_OP_UNMAP_PAGES:
		return pkvm_guest_iommu_unmap(hyp_vcpu);
	}

	smccc_set_retval(vcpu, SMCCC_RET_NOT_SUPPORTED, 0, 0, 0);
	return true;
}
