/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_NAT_H_
#define _IPA_IPACM_NAT_H_

#include <linux/types.h>

struct ipa;

#define IPA_IPACM_NAT_PDN_COUNT	5

int ipa_ipacm_nat_start(struct ipa *ipa);
void ipa_ipacm_nat_stop(struct ipa *ipa);
void ipa_ipacm_nat_exit(struct ipa *ipa);
int ipa_ipacm_nat_reset(struct ipa *ipa);
int ipa_ipacm_nat_prepare(struct ipa *ipa);
bool ipa_ipacm_nat_ready(struct ipa *ipa);
int ipa_ipacm_ipv6ct_prepare(struct ipa *ipa);
bool ipa_ipacm_ipv6ct_ready(struct ipa *ipa);
long ipa_ipacm_nat_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			 void __user *argp, unsigned int ptr_size);

#endif /* _IPA_IPACM_NAT_H_ */
