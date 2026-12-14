/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_IPA_USB_H_
#define _QCOM_IPA_USB_H_

#include <linux/types.h>

struct sk_buff;

/* Receive transfers negotiated with the modem by Android QTI. */
#define IPA_USB_RMNET_SIZE	(31 * 1024)
#define IPA_USB_DPL_SIZE	(16 * 1024)

struct ipa_usb_port {
	bool dpl;
	void (*state)(struct ipa_usb_port *port, bool up, u32 tx, u32 rx);
	void (*receive)(struct ipa_usb_port *port, struct sk_buff *skb);
};

/* These calls sleep. Receive takes ownership, transmit does so on success. */
int ipa_usb_connect(struct ipa_usb_port *port);
void ipa_usb_disconnect(struct ipa_usb_port *port);
int ipa_usb_transmit(struct ipa_usb_port *port, struct sk_buff *skb);

#endif
