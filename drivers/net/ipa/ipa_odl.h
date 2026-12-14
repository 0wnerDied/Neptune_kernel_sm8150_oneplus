/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_ODL_H_
#define _IPA_ODL_H_

#include <linux/types.h>

struct ipa;
struct sk_buff;

void ipa_odl_init(struct ipa *ipa);
void ipa_odl_exit(struct ipa *ipa);
void ipa_odl_modem(struct ipa *ipa, bool ready);
void ipa_odl_rx(struct ipa *ipa, struct sk_buff *skb);

#endif
