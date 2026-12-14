/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_USB_H_
#define _IPA_USB_H_

#include <linux/soc/qcom/ipa-usb.h>

struct ipa;
struct ipa_endpoint;

void ipa_usb_modem(struct ipa *ipa, bool ready);
void ipa_usb_receive(struct ipa_endpoint *endpoint, struct sk_buff *skb);

#endif
