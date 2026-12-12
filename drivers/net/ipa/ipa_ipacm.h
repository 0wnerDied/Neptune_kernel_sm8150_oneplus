/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_H_
#define _IPA_IPACM_H_

#include <linux/types.h>

struct ipa;
struct ipa_endpoint;
struct ipa_ipacm_header;
struct ipa_ipacm_ext_prop;

int ipa_ipacm_start(struct ipa *ipa);
void ipa_ipacm_setup_done(struct ipa *ipa, int result);
void ipa_ipacm_stop(struct ipa *ipa);
const struct ipa_ipacm_header *ipa_ipacm_wlan_header(struct ipa *ipa, const char *name);
const struct ipa_endpoint *ipa_ipacm_client_endpoint(struct ipa *ipa, unsigned long client);
int ipa_ipacm_install_modem_rules(struct ipa *ipa, const struct ipa_ipacm_ext_prop *rules, u32 count);

#endif /* _IPA_IPACM_H_ */
