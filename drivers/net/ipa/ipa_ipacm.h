/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_H_
#define _IPA_IPACM_H_

struct ipa;

int ipa_ipacm_start(struct ipa *ipa);
void ipa_ipacm_stop(struct ipa *ipa);

#endif /* _IPA_IPACM_H_ */
