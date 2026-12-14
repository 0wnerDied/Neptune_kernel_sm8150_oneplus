// SPDX-License-Identifier: GPL-2.0-only
/* AP GSI transport for the modem's dedicated USB pipes on OnePlus SM8150. */

#include <linux/cleanup.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/rcupdate.h>
#include <linux/skbuff.h>

#include "ipa.h"
#include "ipa_usb.h"

/* Serialize modem removal with gadget link changes and GSI submissions. */
static DEFINE_MUTEX(ipa_usb_lock);
static struct ipa *ipa_usb_device;

static struct ipa_endpoint *ipa_usb_rx_endpoint(struct ipa *ipa, bool dpl)
{
	return ipa->name_map[dpl ? IPA_ENDPOINT_USB_DPL_RX : IPA_ENDPOINT_USB_RX];
}

int ipa_usb_connect(struct ipa_usb_port *port)
{
	struct ipa_endpoint *rx, *tx;
	struct ipa *ipa;
	int ret;

	if (!port || !port->state || !port->receive)
		return -EINVAL;

	guard(mutex)(&ipa_usb_lock);
	ipa = ipa_usb_device;
	if (!ipa)
		return -ENODEV;

	rx = ipa_usb_rx_endpoint(ipa, port->dpl);
	tx = port->dpl ? NULL : ipa->name_map[IPA_ENDPOINT_USB_TX];
	if (rcu_access_pointer(rx->usb))
		return -EBUSY;

	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret)
		return ret;

	if (tx) {
		ret = ipa_endpoint_enable_one(tx);
		if (ret)
			goto power_put;
	}
	ret = ipa_endpoint_enable_one(rx);
	if (ret) {
		if (tx)
			ipa_endpoint_disable_one(tx);
		goto power_put;
	}

	rcu_assign_pointer(rx->usb, port);
	port->state(port, true, tx ? tx->endpoint_id : U32_MAX, rx->endpoint_id);

	return 0;

power_put:
	pm_runtime_mark_last_busy(ipa->dev);
	pm_runtime_put_autosuspend(ipa->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(ipa_usb_connect);

static void ipa_usb_stop(struct ipa_endpoint *rx)
{
	struct ipa_usb_port *port;
	struct ipa *ipa = rx->ipa;

	port = rcu_dereference_protected(rx->usb, lockdep_is_held(&ipa_usb_lock));
	if (!port)
		return;

	RCU_INIT_POINTER(rx->usb, NULL);
	port->state(port, false, 0, 0);
	if (!port->dpl)
		ipa_endpoint_disable_one(ipa->name_map[IPA_ENDPOINT_USB_TX]);
	ipa_endpoint_disable_one(rx);
	synchronize_rcu();
	pm_runtime_mark_last_busy(ipa->dev);
	pm_runtime_put_autosuspend(ipa->dev);
}

void ipa_usb_disconnect(struct ipa_usb_port *port)
{
	struct ipa_endpoint *rx;

	guard(mutex)(&ipa_usb_lock);
	if (!ipa_usb_device)
		return;

	rx = ipa_usb_rx_endpoint(ipa_usb_device, port->dpl);
	if (rcu_access_pointer(rx->usb) == port)
		ipa_usb_stop(rx);
}
EXPORT_SYMBOL_GPL(ipa_usb_disconnect);

int ipa_usb_transmit(struct ipa_usb_port *port, struct sk_buff *skb)
{
	struct ipa *ipa;

	if (!skb->len || skb->len > IPA_USB_RMNET_SIZE)
		return -EMSGSIZE;

	guard(mutex)(&ipa_usb_lock);
	ipa = ipa_usb_device;
	if (!ipa || rcu_access_pointer(ipa->name_map[IPA_ENDPOINT_USB_RX]->usb) != port)
		return -ENOTCONN;

	return ipa_endpoint_skb_tx(ipa->name_map[IPA_ENDPOINT_USB_TX], skb);
}
EXPORT_SYMBOL_GPL(ipa_usb_transmit);

void ipa_usb_receive(struct ipa_endpoint *endpoint, struct sk_buff *skb)
{
	struct ipa_usb_port *port;

	if (!skb)
		return;

	guard(rcu)();
	port = rcu_dereference(endpoint->usb);
	if (port)
		port->receive(port, skb);
	else
		kfree_skb(skb);
}

void ipa_usb_modem(struct ipa *ipa, bool ready)
{
	if (!ipa->name_map[IPA_ENDPOINT_USB_TX])
		return;

	guard(mutex)(&ipa_usb_lock);
	if (ready) {
		ipa_usb_device = ipa;
	} else if (ipa_usb_device == ipa) {
		ipa_usb_device = NULL;
		ipa_usb_stop(ipa->name_map[IPA_ENDPOINT_USB_RX]);
		ipa_usb_stop(ipa->name_map[IPA_ENDPOINT_USB_DPL_RX]);
	}
}
