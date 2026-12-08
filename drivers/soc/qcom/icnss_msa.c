// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/firmware/qcom,scm.h>
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/firmware/qcom/qcom_scm.h>

#include "icnss_msa.h"

static const struct qcom_scm_vmperm icnss_msa_hlos_perms[] = {
	{ QCOM_SCM_VMID_HLOS, QCOM_SCM_PERM_RWX },
};

static const struct qcom_scm_vmperm icnss_msa_wlan_perms[] = {
	{ QCOM_SCM_VMID_MSS_MSA, QCOM_SCM_PERM_RW },
	{ QCOM_SCM_VMID_WLAN, QCOM_SCM_PERM_RW },
	{ QCOM_SCM_VMID_WLAN_CE, QCOM_SCM_PERM_RW },
};

int icnss_msa_assign_region(struct icnss_mem_region_info *region,
			    enum icnss_msa_perm perm)
{
	const struct qcom_scm_vmperm * const owner_perms[] = {
		[ICNSS_MSA_PERM_HLOS_ALL] = icnss_msa_hlos_perms,
		[ICNSS_MSA_PERM_WLAN_HW_RW] = icnss_msa_wlan_perms,
	};
	const unsigned int owner_count[] = {
		[ICNSS_MSA_PERM_HLOS_ALL] = ARRAY_SIZE(icnss_msa_hlos_perms),
		[ICNSS_MSA_PERM_WLAN_HW_RW] = ARRAY_SIZE(icnss_msa_wlan_perms) -
					    !!region->secure_flag,
	};
	enum icnss_msa_perm current_perm = region->perm;
	u64 owners = 0;
	unsigned int i;
	int ret;

	if ((unsigned int)current_perm >= ICNSS_MSA_PERM_MAX ||
	    (unsigned int)perm >= ICNSS_MSA_PERM_MAX)
		return -EINVAL;
	if (current_perm == perm)
		return 0;
	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	for (i = 0; i < owner_count[current_perm]; i++)
		owners |= BIT_ULL(owner_perms[current_perm][i].vmid);

	ret = qcom_scm_assign_mem(region->reg_addr, region->size, &owners,
				  owner_perms[perm], owner_count[perm]);
	if (!ret)
		region->perm = perm;

	return ret;
}
