/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ICNSS_MSA_H_
#define _ICNSS_MSA_H_

#include <linux/types.h>

struct device;

enum icnss_msa_perm {
	ICNSS_MSA_PERM_HLOS_ALL,
	ICNSS_MSA_PERM_WLAN_HW_RW,
	ICNSS_MSA_PERM_MAX,
};

struct icnss_mem_region_info {
	u64 reg_addr;
	u32 size;
	u8 secure_flag;
	enum icnss_msa_perm perm;
};

void *icnss_msa_map_reserved(struct device *dev, phys_addr_t *addr, u32 *size);
int icnss_msa_assign_region(struct icnss_mem_region_info *region,
			    enum icnss_msa_perm perm);

#endif /* _ICNSS_MSA_H_ */
