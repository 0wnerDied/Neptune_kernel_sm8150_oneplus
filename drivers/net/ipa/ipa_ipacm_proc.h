/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_PROC_H_
#define _IPA_IPACM_PROC_H_

#include <linux/types.h>

struct ipa;

int ipa_ipacm_proc_pin(struct ipa *ipa, u32 handle, u16 *slot);
void ipa_ipacm_proc_unpin(struct ipa *ipa, u32 handle);
int ipa_ipacm_proc_publish(struct ipa *ipa);
void ipa_ipacm_proc_reset(struct ipa *ipa);
int ipa_ipacm_proc_batch(struct ipa *ipa, void __user *arg, bool add);
void ipa_ipacm_proc_exit(struct ipa *ipa);

#endif /* _IPA_IPACM_PROC_H_ */
