/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_RULE_H_
#define _IPA_IPACM_RULE_H_

#include <linux/types.h>

struct ipa_ipacm_rule_attrib;
struct ipa_ipacm_rule_eq;

/* Maximum serialized byte count, including the 64-bit rule header. */
#define IPA_IPACM_RULE_SIZE	152

int ipa_ipacm_rule_eq(u32 ip, const struct ipa_ipacm_rule_attrib *attrib,
		     struct ipa_ipacm_rule_eq *eq, bool legacy);
int ipa_ipacm_rule_write(const struct ipa_ipacm_rule_eq *eq, u8 *body);
int ipa_ipacm_generate_filter_eq(void __user *arg);

#endif /* _IPA_IPACM_RULE_H_ */
