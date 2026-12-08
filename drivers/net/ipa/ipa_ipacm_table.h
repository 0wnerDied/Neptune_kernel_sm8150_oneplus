/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_TABLE_H_
#define _IPA_IPACM_TABLE_H_

#include <linux/types.h>

struct ipa;

long ipa_ipacm_table_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			   void __user *argp, unsigned int ptr_size);
int ipa_ipacm_table_quiesce(struct ipa *ipa);
bool ipa_ipacm_table_exit(struct ipa *ipa);

#endif /* _IPA_IPACM_TABLE_H_ */
