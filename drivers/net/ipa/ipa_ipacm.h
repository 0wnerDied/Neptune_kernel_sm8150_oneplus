/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_H_
#define _IPA_IPACM_H_

struct ipa;
struct ipa_endpoint;

int ipa_ipacm_start(struct ipa *ipa);
void ipa_ipacm_stop(struct ipa *ipa);
const struct ipa_endpoint *ipa_ipacm_client_endpoint(struct ipa *ipa, unsigned long client);

#endif /* _IPA_IPACM_H_ */
