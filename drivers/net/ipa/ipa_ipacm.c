// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013-2020, The Linux Foundation. All rights reserved. */

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/if.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/poll.h>
#include <linux/rcupdate.h>
#include <linux/skbuff.h>
#include <linux/soc/qcom/ipa-legacy.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "ipa.h"
#include "ipa_ipacm.h"
#include "ipa_ipacm_header.h"
#include "ipa_ipacm_nat.h"
#include "ipa_ipacm_rmnet.h"
#include "ipa_ipacm_rule.h"
#include "ipa_ipacm_table.h"
#include "ipa_qmi.h"
#include "ipa_wdi.h"

#define IPA_IPACM_HW_V4_1	15
#define IPA_IPACM_EVENT_LIMIT	128
#define IPA_IPACM_WLAN_CACHE_MAX	64
#define IPA_IPACM_SETUP_TIMEOUT		(5 * HZ)

#define IPA_WLAN_EVT_CLIENT_CONNECT	0
#define IPA_WLAN_EVT_CLIENT_DISCONNECT	1
#define IPA_WLAN_EVT_AP_CONNECT		6
#define IPA_WLAN_EVT_AP_DISCONNECT	7
#define IPA_WLAN_EVT_STA_CONNECT	8
#define IPA_WLAN_EVT_STA_DISCONNECT	9
#define IPA_WLAN_EVT_CLIENT_CONNECT_EX	10
#define IPA_WLAN_HDR_ATTRIB_MAC_ADDR	0

struct ipa_ipacm_wlan_msg {
	char name[IPA_IPACM_NAME_MAX];
	u8 mac_addr[ETH_ALEN];
};

struct ipa_ipacm_wlan_hdr_attrib {
	u32 attrib_type;
	u8 offset;
	union {
		u8 mac_addr[ETH_ALEN];
		u8 sta_id;
	} u;
};

struct ipa_ipacm_wlan_msg_ex {
	char name[IPA_IPACM_NAME_MAX];
	u8 num_of_attribs;
	struct ipa_ipacm_wlan_hdr_attrib attribs[];
};

struct ipa_ipacm_wlan_cache_entry {
	struct list_head node;
	u8 type;
	u16 len;
	u8 data[];
};

static_assert(sizeof(struct ipa_ipacm_event) == 4);
static_assert(sizeof(struct ipa_ipacm_query_interface) == 48);
static_assert(sizeof(struct ipa_ipacm_query_props) == 36);
static_assert(sizeof(struct ipa_ipacm_tx_prop) == 196);
static_assert(sizeof(struct ipa_ipacm_rx_prop) == 160);
static_assert(offsetof(struct ipa_ipacm_rx_prop, attrib.metadata) == 28);
static_assert(sizeof(struct ipa_ipacm_header) == 172);
static_assert(sizeof(struct ipa_ipacm_write_qmapid) == 8);
static_assert(sizeof(struct ipa_ioc_rm_dependency) == 8);
static_assert(IPA_IPACM_RM_ADD_DEPENDENCY == 0xc008cf1dU);
static_assert(IPA_IPACM_RM_DEL_DEPENDENCY == 0xc008cf1eU);
static_assert(sizeof(struct ipa_ipacm_wlan_msg) == 38);
static_assert(sizeof(struct ipa_ipacm_wlan_hdr_attrib) == 12);
static_assert(offsetof(struct ipa_ipacm_wlan_msg_ex, attribs) == 36);

struct ipa_ipacm_interface {
	struct list_head node;
	char name[IPA_IPACM_NAME_MAX];
	struct ipa_ipacm_tx_prop tx[2];
	struct ipa_ipacm_rx_prop rx[2];
	struct ipa_ipacm_header headers[2];
};

struct ipa_ipacm {
	struct miscdevice misc;
	struct miscdevice teth_misc;
	struct kref ref;
	struct mutex lock;
	struct ipa *ipa;
	struct mutex read_lock;
	struct list_head interfaces;
	struct list_head wlan_clients;
	unsigned int wlan_client_count;
	struct sk_buff_head events;
	wait_queue_head_t wait;
	int setup_result;
	bool fw_requested;
	bool closed;
	bool teth_registered;
};

static struct ipa_ipacm __rcu *ipa_ipacm_device;
static DEFINE_MUTEX(ipa_ipacm_device_lock);

static void ipa_ipacm_free(struct kref *ref)
{
	struct ipa_ipacm *ctx = container_of(ref, struct ipa_ipacm, ref);
	struct ipa_ipacm_wlan_cache_entry *entry, *next_entry;
	struct ipa_ipacm_interface *iface, *next;

	list_for_each_entry_safe(iface, next, &ctx->interfaces, node) {
		list_del(&iface->node);
		kfree(iface);
	}
	list_for_each_entry_safe(entry, next_entry, &ctx->wlan_clients, node) {
		list_del(&entry->node);
		kfree(entry);
	}
	skb_queue_purge(&ctx->events);
	put_device(ctx->misc.parent);
	kfree(ctx);
}

DEFINE_FREE(ipa_ipacm_put, struct ipa_ipacm *, if (_T) kref_put(&_T->ref, ipa_ipacm_free));

static struct ipa_ipacm *ipa_ipacm_get(struct device *dev)
{
	struct ipa_ipacm *ctx;

	guard(rcu)();
	ctx = rcu_dereference(ipa_ipacm_device);
	if (!ctx || ctx->misc.parent != dev || !kref_get_unless_zero(&ctx->ref))
		return NULL;

	return ctx;
}

int ipa_ipacm_install_modem_rules(struct ipa *ipa, const struct ipa_ipacm_ext_prop *rules, u32 count)
{
	struct ipa_ipacm *ctx __free(ipa_ipacm_put) = ipa_ipacm_get(ipa->dev);

	if (!ctx)
		return -ENODEV;
	guard(mutex)(&ctx->lock);
	if (ctx->ipa != ipa)
		return -ENODEV;

	return ipa_ipacm_table_modem(ipa, rules, count);
}

static struct ipa_ipacm_interface *ipa_ipacm_find(struct ipa_ipacm *ctx, const char *name)
{
	struct ipa_ipacm_interface *iface;

	lockdep_assert_held(&ctx->lock);
	list_for_each_entry(iface, &ctx->interfaces, node)
		if (!strcmp(name, iface->name))
			return iface;
	return NULL;
}

static bool ipa_ipacm_wlan_is_connect(u8 type)
{
	return type == IPA_WLAN_EVT_CLIENT_CONNECT ||
	       type == IPA_WLAN_EVT_AP_CONNECT ||
	       type == IPA_WLAN_EVT_STA_CONNECT ||
	       type == IPA_WLAN_EVT_CLIENT_CONNECT_EX;
}

static bool ipa_ipacm_wlan_is_disconnect(u8 type)
{
	return type == IPA_WLAN_EVT_CLIENT_DISCONNECT ||
	       type == IPA_WLAN_EVT_AP_DISCONNECT ||
	       type == IPA_WLAN_EVT_STA_DISCONNECT;
}

static bool ipa_ipacm_wlan_entry_matches_mac(const struct ipa_ipacm_wlan_cache_entry *entry,
					     const u8 mac[ETH_ALEN])
{
	if (entry->type == IPA_WLAN_EVT_CLIENT_CONNECT_EX) {
		const struct ipa_ipacm_wlan_msg_ex *msg_ex;
		unsigned int i, max_attribs;

		if (entry->len < sizeof(*msg_ex))
			return false;
		msg_ex = (const struct ipa_ipacm_wlan_msg_ex *)entry->data;
		max_attribs = (entry->len - sizeof(*msg_ex)) /
			      sizeof(struct ipa_ipacm_wlan_hdr_attrib);
		if (msg_ex->num_of_attribs < max_attribs)
			max_attribs = msg_ex->num_of_attribs;
		for (i = 0; i < max_attribs; i++) {
			if (msg_ex->attribs[i].attrib_type ==
			    IPA_WLAN_HDR_ATTRIB_MAC_ADDR &&
			    !memcmp(msg_ex->attribs[i].u.mac_addr, mac, ETH_ALEN))
				return true;
		}
		return false;
	}

	if (entry->len >= sizeof(struct ipa_ipacm_wlan_msg)) {
		const struct ipa_ipacm_wlan_msg *msg =
			(const struct ipa_ipacm_wlan_msg *)entry->data;

		return !memcmp(msg->mac_addr, mac, ETH_ALEN);
	}

	return false;
}

static void ipa_ipacm_wlan_cache_update(struct ipa_ipacm *ctx, u8 type,
					const void *data, u16 len,
					struct ipa_ipacm_wlan_cache_entry *new_entry)
{
	struct ipa_ipacm_wlan_cache_entry *entry, *next;

	lockdep_assert_held(&ctx->events.lock);

	if (new_entry) {
		if (ctx->wlan_client_count >= IPA_IPACM_WLAN_CACHE_MAX) {
			entry = list_first_entry(&ctx->wlan_clients,
						 struct ipa_ipacm_wlan_cache_entry, node);
			list_del(&entry->node);
			kfree(entry);
			ctx->wlan_client_count--;
		}
		list_add_tail(&new_entry->node, &ctx->wlan_clients);
		ctx->wlan_client_count++;
		return;
	}

	if (!ipa_ipacm_wlan_is_disconnect(type) ||
	    len < sizeof(struct ipa_ipacm_wlan_msg))
		return;

	const struct ipa_ipacm_wlan_msg *discon = data;

	list_for_each_entry_safe(entry, next, &ctx->wlan_clients, node) {
		if (ipa_ipacm_wlan_entry_matches_mac(entry, discon->mac_addr)) {
			list_del(&entry->node);
			kfree(entry);
			ctx->wlan_client_count--;
		}
	}
}

int ipa_legacy_wlan_event(struct device *ipa_dev, u8 type, const void *data, u16 len)
{
	const struct ipa_ipacm_event event = { .msg_type = type, .msg_len = len };
	struct ipa_ipacm_wlan_cache_entry *cache_entry = NULL;
	struct ipa_ipacm *ctx;
	struct sk_buff *skb;
	int ret = 0;

	guard(rcu)();
	ctx = rcu_dereference(ipa_ipacm_device);
	if (!ctx || ctx->misc.parent != ipa_dev)
		return -ENODEV;
	if (len && !data)
		return -EINVAL;
	skb = alloc_skb(sizeof(event) + len, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, &event, sizeof(event));
	if (len)
		skb_put_data(skb, data, len);

	if (len && ipa_ipacm_wlan_is_connect(type)) {
		cache_entry = kmalloc(struct_size(cache_entry, data, len), GFP_ATOMIC);
		if (cache_entry) {
			cache_entry->type = type;
			cache_entry->len = len;
			memcpy(cache_entry->data, data, len);
		}
	}

	scoped_guard(spinlock_irqsave, &ctx->events.lock) {
		if (READ_ONCE(ctx->closed)) {
			ret = -ENODEV;
		} else {
			ipa_ipacm_wlan_cache_update(ctx, type, data, len, cache_entry);
			cache_entry = NULL;
			if (skb_queue_len(&ctx->events) >= IPA_IPACM_EVENT_LIMIT)
				ret = -ENOSPC;
			else
				__skb_queue_tail(&ctx->events, skb);
		}
	}
	kfree(cache_entry);
	if (ret)
		kfree_skb(skb);
	else
		wake_up_interruptible(&ctx->wait);
	return ret;
}
EXPORT_SYMBOL_GPL(ipa_legacy_wlan_event);

int ipa_legacy_wlan_register(struct device *ipa_dev, const struct ipa_legacy_wlan_iface *wlan)
{
	struct ipa_ipacm *ctx __free(ipa_ipacm_put) = ipa_ipacm_get(ipa_dev);
	struct ipa_ipacm_interface *iface __free(kfree) = NULL;
	struct ipa_ipacm_interface *old;
	unsigned int i;

	if (!ctx)
		return -ENODEV;
	if (!wlan || !wlan->name || !wlan->name[0] || strnlen(wlan->name, IFNAMSIZ) == IFNAMSIZ)
		return -EINVAL;
	iface = kzalloc_obj(*iface);
	if (!iface)
		return -ENOMEM;
	strscpy(iface->name, wlan->name);

	for (i = 0; i < ARRAY_SIZE(iface->headers); i++) {
		const struct ipa_legacy_wlan_header *src = &wlan->headers[i];
		struct ipa_ipacm_header *hdr = &iface->headers[i];
		struct ipa_ipacm_tx_prop *tx = &iface->tx[i];
		struct ipa_ipacm_rx_prop *rx = &iface->rx[i];

		if (!src->data || src->len > sizeof(hdr->data) ||
		    src->len < ETH_ALEN || src->dst_mac_offset > src->len - ETH_ALEN)
			return -EINVAL;
		snprintf(hdr->name, sizeof(hdr->name), "%s_ipv%d", iface->name, i ? 6 : 4);
		memcpy(hdr->data, src->data, src->len);
		hdr->length = src->len;
		hdr->type = src->type;
		hdr->partial = 1;
		hdr->eth_offset_valid = 1;
		hdr->eth_offset = src->dst_mac_offset;

		tx->ip = rx->ip = i;
		tx->type = rx->type = src->type;
		tx->dst_pipe = IPA_IPACM_WLAN_CONSUMER;
		tx->alt_dst_pipe = wlan->alt_dst_pipe;
		strscpy(tx->header, hdr->name);
		rx->src_pipe = IPA_IPACM_WLAN_PRODUCER;
		if (wlan->metadata_valid) {
			rx->attrib.attrib_mask = IPA_IPACM_FILTER_METADATA;
			rx->attrib.metadata = (__force u32)wlan->metadata;
			rx->attrib.metadata_mask = (__force u32)wlan->metadata_mask;
		}
	}

	guard(mutex)(&ctx->lock);
	if (READ_ONCE(ctx->closed))
		return -ENODEV;
	old = ipa_ipacm_find(ctx, iface->name);
	if (old) {
		list_replace(&old->node, &iface->node);
		kfree(old);
	} else {
		list_add_tail(&iface->node, &ctx->interfaces);
	}
	retain_and_null_ptr(iface);
	return 0;
}
EXPORT_SYMBOL_GPL(ipa_legacy_wlan_register);

int ipa_legacy_wlan_unregister(struct device *ipa_dev, const char *name)
{
	struct ipa_ipacm *ctx __free(ipa_ipacm_put) = ipa_ipacm_get(ipa_dev);
	struct ipa_ipacm_interface *iface;

	if (!ctx)
		return -ENODEV;
	if (!name)
		return -EINVAL;
	guard(mutex)(&ctx->lock);
	iface = ipa_ipacm_find(ctx, name);
	if (!iface)
		return -ENOENT;
	list_del(&iface->node);
	kfree(iface);
	return 0;
}
EXPORT_SYMBOL_GPL(ipa_legacy_wlan_unregister);

static int ipa_ipacm_open(struct inode *inode, struct file *file)
{
	struct ipa_ipacm *ctx = container_of(file->private_data, struct ipa_ipacm, misc);

	if (READ_ONCE(ctx->closed))
		return -ENODEV;
	kref_get(&ctx->ref);
	file->private_data = ctx;
	return nonseekable_open(inode, file);
}

static int ipa_ipacm_release(struct inode *inode, struct file *file)
{
	struct ipa_ipacm *ctx = file->private_data;

	kref_put(&ctx->ref, ipa_ipacm_free);
	return 0;
}

static ssize_t ipa_ipacm_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct ipa_ipacm *ctx = file->private_data;
	struct sk_buff *skb;
	ssize_t ret;

	if (!count)
		return 0;
	for (;;) {
		scoped_guard(mutex, &ctx->read_lock) {
			if (READ_ONCE(ctx->closed))
				return -ENODEV;
			skb = skb_dequeue(&ctx->events);
			if (skb) {
				ret = skb->len;
				if (count < skb->len)
					ret = -EMSGSIZE;
				else if (copy_to_user(buf, skb->data, skb->len))
					ret = -EFAULT;
				if (ret < 0) {
					skb_queue_head(&ctx->events, skb);
					wake_up_interruptible(&ctx->wait);
				} else {
					consume_skb(skb);
				}
				return ret;
			}
		}
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(ctx->wait, READ_ONCE(ctx->closed) ||
					       !skb_queue_empty_lockless(&ctx->events));
		if (ret)
			return ret;
	}
}

static __poll_t ipa_ipacm_poll(struct file *file, poll_table *wait)
{
	struct ipa_ipacm *ctx = file->private_data;

	poll_wait(file, &ctx->wait, wait);
	if (READ_ONCE(ctx->closed))
		return EPOLLHUP;
	return skb_queue_empty_lockless(&ctx->events) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static ssize_t ipa_ipacm_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct ipa_ipacm *ctx = file->private_data;
	char command[4];

	if (!count)
		return 0;
	if (count >= sizeof(command))
		return -EINVAL;
	if (copy_from_user(command, buf, count))
		return -EFAULT;
	command[count] = '\0';
	if (strcmp(strim(command), "1"))
		return -EINVAL;

	/* Android init needs to continue while the GSI firmware starts. */
	guard(mutex)(&ctx->lock);
	if (!ctx->ipa)
		return -ENODEV;
	if (READ_ONCE(ctx->ipa->fw_load_finished)) {
		if (ctx->setup_result && ctx->setup_result != -EINPROGRESS)
			return ctx->setup_result;
		return count;
	}
	if (!ctx->fw_requested && !READ_ONCE(ctx->ipa->setup_complete)) {
		ctx->fw_requested = true;
		WRITE_ONCE(ctx->setup_result, -EINPROGRESS);
		mod_delayed_work(system_wq, &ctx->ipa->fw_load_work, 0);
	}

	return count;
}

const struct ipa_ipacm_header *ipa_ipacm_wlan_header(struct ipa *ipa, const char *name)
{
	struct ipa_ipacm_interface *iface;
	struct ipa_ipacm *ctx;
	unsigned int i;

	guard(rcu)();
	ctx = rcu_dereference(ipa_ipacm_device);
	if (!ctx || ctx->misc.parent != ipa->dev)
		return NULL;

	/* The caller holds the interface registry mutex through its use. */
	lockdep_assert_held(&ctx->lock);
	list_for_each_entry(iface, &ctx->interfaces, node)
		for (i = 0; i < ARRAY_SIZE(iface->headers); i++)
			if (!strcmp(name, iface->headers[i].name))
				return &iface->headers[i];

	return NULL;
}

static long ipa_ipacm_copy_header(struct ipa_ipacm *ctx, void __user *arg)
{
	const struct ipa_ipacm_header *header;
	struct ipa_ipacm_header rmnet_header;
	char name[IPA_IPACM_NAME_MAX];
	int ret;

	if (copy_from_user(name, arg, sizeof(name)))
		return -EFAULT;
	if (!memchr(name, '\0', sizeof(name)))
		return -EINVAL;
	guard(mutex)(&ctx->lock);
	if (!ctx->ipa)
		return -ENODEV;
	header = ipa_ipacm_header_find(ctx->ipa, name);
	if (!header)
		header = ipa_ipacm_wlan_header(ctx->ipa, name);
	if (header)
		return copy_to_user(arg, header, sizeof(*header)) ? -EFAULT : 0;
	ret = ipa_ipacm_rmnet_header(ctx->ipa, name, &rmnet_header);
	if (ret)
		return ret;
	return copy_to_user(arg, &rmnet_header, sizeof(rmnet_header)) ? -EFAULT : 0;
}

static long ipa_ipacm_query_interface(struct ipa_ipacm *ctx, void __user *arg)
{
	struct ipa_ipacm_query_interface query = {};
	struct ipa_ipacm_interface *iface;
	int ret;

	if (copy_from_user(query.name, arg, sizeof(query.name)))
		return -EFAULT;
	if (!memchr(query.name, '\0', sizeof(query.name)))
		return -EINVAL;
	scoped_guard(mutex, &ctx->lock) {
		iface = ipa_ipacm_find(ctx, query.name);
		if (iface) {
			query.tx_count = ARRAY_SIZE(iface->tx);
			query.rx_count = ARRAY_SIZE(iface->rx);
			query.exception_pipe = IPA_IPACM_AP_LAN_CONSUMER;
		} else {
			if (!ctx->ipa)
				return -ENODEV;
			ret = ipa_ipacm_rmnet_query(ctx->ipa, &query);
			if (ret)
				return ret;
			query.ext_count = ipa_qmi_ipacm_ext_count(ctx->ipa);
		}
	}
	return copy_to_user(arg, &query, sizeof(query)) ? -EFAULT : 0;
}

static long ipa_ipacm_query_props(struct ipa_ipacm *ctx, void __user *arg, bool tx)
{
	struct ipa_ipacm_query_props query;
	struct ipa_ipacm_interface *iface;
	const void *props;
	size_t size;

	if (copy_from_user(&query, arg, sizeof(query)))
		return -EFAULT;
	if (!memchr(query.name, '\0', sizeof(query.name)))
		return -EINVAL;
	guard(mutex)(&ctx->lock);
	iface = ipa_ipacm_find(ctx, query.name);
	if (!iface) {
		if (!ctx->ipa)
			return -ENODEV;
		return ipa_ipacm_rmnet_props(ctx->ipa, &query, arg + sizeof(query), tx);
	}
	if (query.count != (tx ? ARRAY_SIZE(iface->tx) : ARRAY_SIZE(iface->rx)))
		return -EINVAL;
	props = tx ? (const void *)iface->tx : iface->rx;
	size = tx ? sizeof(iface->tx) : sizeof(iface->rx);
	return copy_to_user(arg + sizeof(query), props, size) ? -EFAULT : 0;
}

static int ipa_ipacm_query_ext(struct ipa_ipacm *ctx, void __user *arg)
{
	char name[IPA_IPACM_NAME_MAX];
	u8 mux_id;

	if (copy_from_user(name, arg, sizeof(name)))
		return -EFAULT;
	if (!memchr(name, '\0', sizeof(name)))
		return -EINVAL;
	guard(mutex)(&ctx->lock);
	if (!ctx->ipa)
		return -ENODEV;
	if (!ipa_ipacm_rmnet_mux(ctx->ipa, name, &mux_id))
		return -ENOENT;

	return ipa_qmi_ipacm_query_ext(ctx->ipa, arg, mux_id);
}

const struct ipa_endpoint *ipa_ipacm_client_endpoint(struct ipa *ipa, unsigned long client)
{
	enum ipa_endpoint_name name;

	switch (client) {
	case IPA_IPACM_WLAN_PRODUCER:
		name = IPA_ENDPOINT_UC_WLAN_TX;
		break;
	case IPA_IPACM_WLAN_CONSUMER:
		name = IPA_ENDPOINT_UC_WLAN_RX;
		break;
	case IPA_IPACM_AP_LAN_CONSUMER:
		name = IPA_ENDPOINT_AP_LAN_RX;
		break;
	case IPA_IPACM_AP_WAN_PRODUCER:
		name = IPA_ENDPOINT_AP_MODEM_TX;
		break;
	case IPA_IPACM_AP_WAN_CONSUMER:
		name = IPA_ENDPOINT_AP_MODEM_RX;
		break;
	case IPA_IPACM_AP_COMMAND_PRODUCER:
		name = IPA_ENDPOINT_AP_COMMAND_TX;
		break;
	case IPA_IPACM_MODEM_LAN_CONSUMER:
		name = IPA_ENDPOINT_MODEM_LAN_RX;
		break;
	case IPA_IPACM_MODEM_WAN_PRODUCER:
		name = IPA_ENDPOINT_MODEM_AP_TX;
		break;
	case IPA_IPACM_MODEM_WAN_CONSUMER:
		name = IPA_ENDPOINT_MODEM_AP_RX;
		break;
	case IPA_IPACM_MODEM_COMMAND_PRODUCER:
		name = IPA_ENDPOINT_MODEM_COMMAND_TX;
		break;
	default:
		return ERR_PTR(-EOPNOTSUPP);
	}

	return ipa->name_map[name];
}

static int ipa_ipacm_query_endpoint(struct ipa_ipacm *ctx, unsigned long client)
{
	const struct ipa_endpoint *endpoint;

	guard(mutex)(&ctx->lock);
	if (!ctx->ipa)
		return -ENODEV;
	endpoint = ipa_ipacm_client_endpoint(ctx->ipa, client);
	if (IS_ERR(endpoint))
		return PTR_ERR(endpoint);
	return endpoint ? endpoint->endpoint_id : -ENODEV;
}

static long ipa_ipacm_write_qmapid(struct ipa_ipacm *ctx, void __user *arg)
{
	struct ipa_ipacm_write_qmapid req;
	const struct ipa_endpoint *endpoint;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	endpoint = ipa_ipacm_client_endpoint(ctx->ipa, req.client);
	if (IS_ERR(endpoint) || !endpoint || !endpoint->toward_ipa)
		return -EINVAL;

	if (req.client == IPA_IPACM_WLAN_PRODUCER) {
		ret = ipa_wdi2_write_qmap_id(ctx->ipa, endpoint->endpoint_id,
					     req.qmap_id);
		if (ret)
			return ret;
	}

	return copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;
}

static long ipa_ipacm_cleanup(struct ipa_ipacm *ctx)
{
	int ret;

	ret = ipa_ipacm_table_cleanup(ctx->ipa);
	if (ret)
		return ret;
	ret = ipa_ipacm_header_cleanup(ctx->ipa);
	if (ret)
		return ret;
	return ipa_ipacm_nat_reset(ctx->ipa);
}

static long ipa_ipacm_rm_dependency(void __user *arg)
{
	struct ipa_ioc_rm_dependency dep;

	if (copy_from_user(&dep, arg, sizeof(dep)))
		return -EFAULT;

	return 0;
}

static long ipa_ipacm_query_wlan_client(struct ipa_ipacm *ctx)
{
	struct ipa_ipacm_wlan_cache_entry *entry;
	struct sk_buff_head batch;
	struct sk_buff *skb;
	bool queued = false;
	int ret = 0;

	skb_queue_head_init(&batch);

	scoped_guard(spinlock_irqsave, &ctx->events.lock) {
		if (READ_ONCE(ctx->closed))
			return -ENODEV;
		list_for_each_entry(entry, &ctx->wlan_clients, node) {
			const struct ipa_ipacm_event event = {
				.msg_type = entry->type,
				.msg_len = entry->len,
			};

			skb = alloc_skb(sizeof(event) + entry->len, GFP_ATOMIC);
			if (!skb) {
				ret = -ENOMEM;
				break;
			}
			skb_put_data(skb, &event, sizeof(event));
			skb_put_data(skb, entry->data, entry->len);
			__skb_queue_tail(&batch, skb);
		}
		if (!ret) {
			while ((skb = __skb_dequeue(&batch)) != NULL) {
				if (skb_queue_len(&ctx->events) >= IPA_IPACM_EVENT_LIMIT) {
					kfree_skb(skb);
					break;
				}
				__skb_queue_tail(&ctx->events, skb);
				queued = true;
			}
		}
	}

	__skb_queue_purge(&batch);
	if (queued)
		wake_up_interruptible(&ctx->wait);

	return ret;
}

static long ipa_ipacm_ioctl_arg(struct file *file, unsigned int cmd, void __user *arg,
			       unsigned int ptr_size)
{
	struct ipa_ipacm *ctx = file->private_data;
	const u32 version = IPA_IPACM_HW_V4_1;
	long ret;

	if (READ_ONCE(ctx->closed))
		return -ENODEV;
	if (_IOC_TYPE(cmd) != IPA_IPACM_IOCTL_MAGIC)
		return -ENOTTY;
	/* ipacm can issue its first ioctl before the early-boot write. */
	if (READ_ONCE(ctx->setup_result) == -EINPROGRESS) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible_timeout(ctx->wait,
						       READ_ONCE(ctx->closed) ||
						       READ_ONCE(ctx->setup_result) != -EINPROGRESS,
						       IPA_IPACM_SETUP_TIMEOUT);
		if (ret <= 0)
			return ret ?: -ETIMEDOUT;
	}
	scoped_guard(mutex, &ctx->lock) {
		if (READ_ONCE(ctx->closed) || !ctx->ipa)
			return -ENODEV;
		if (ctx->setup_result)
			return ctx->setup_result == -EINPROGRESS ? -EAGAIN : ctx->setup_result;
		if (!READ_ONCE(ctx->ipa->setup_complete))
			return -EAGAIN;
	}
	/* The endpoint query takes a client ID by value and returns its pipe. */
	if (cmd == IPA_IPACM_QUERY_ENDPOINT)
		return ipa_ipacm_query_endpoint(ctx, (unsigned long)arg);
	if (cmd == IPA_IPACM_QUERY_WLAN_CLIENT)
		return ipa_ipacm_query_wlan_client(ctx);
	/* The legacy commands encode pointer width, while their payloads are fixed. */
	if (_IOC_DIR(cmd) == (_IOC_READ | _IOC_WRITE) && _IOC_SIZE(cmd) == ptr_size) {
		switch (_IOC_NR(cmd)) {
		case IPA_IPACM_GET_HW_VERSION:
			return copy_to_user(arg, &version, sizeof(version)) ? -EFAULT : 0;
		case IPA_IPACM_GENERATE_FILTER_EQ:
			return ipa_ipacm_generate_filter_eq(arg);
		case IPA_IPACM_COPY_HEADER:
			return ipa_ipacm_copy_header(ctx, arg);
		case IPA_IPACM_QUERY_INTERFACE:
			return ipa_ipacm_query_interface(ctx, arg);
		case IPA_IPACM_QUERY_TX:
		case IPA_IPACM_QUERY_RX:
			return ipa_ipacm_query_props(ctx, arg, _IOC_NR(cmd) == IPA_IPACM_QUERY_TX);
		case IPA_IPACM_QUERY_EXT:
			return ipa_ipacm_query_ext(ctx, arg);
		}
	}
	if (!(file->f_mode & FMODE_WRITE))
		return -EBADF;
	guard(mutex)(&ctx->lock);
	if (!ctx->ipa)
		return -ENODEV;
	if (!READ_ONCE(ctx->ipa->setup_complete))
		return -EAGAIN;
	switch (cmd) {
	case IPA_IPACM_CLEANUP:
		return ipa_ipacm_cleanup(ctx);
	case IPA_IPACM_RM_ADD_DEPENDENCY:
	case IPA_IPACM_RM_DEL_DEPENDENCY:
		return ipa_ipacm_rm_dependency(arg);
	}
	if (_IOC_DIR(cmd) == (_IOC_READ | _IOC_WRITE) && _IOC_SIZE(cmd) == ptr_size) {
		switch (_IOC_NR(cmd)) {
		case IPA_IPACM_WRITE_QMAPID:
			return ipa_ipacm_write_qmapid(ctx, arg);
		case _IOC_NR(IPA_IPACM_RM_ADD_DEPENDENCY):
		case _IOC_NR(IPA_IPACM_RM_DEL_DEPENDENCY):
			return ipa_ipacm_rm_dependency(arg);
		}
	}
	ret = ipa_ipacm_header_ioctl(ctx->ipa, cmd, (unsigned long)arg, arg, ptr_size);
	if (ret == -ENOIOCTLCMD)
		ret = ipa_ipacm_table_ioctl(ctx->ipa, cmd, (unsigned long)arg, arg, ptr_size);
	if (ret == -ENOIOCTLCMD)
		ret = ipa_ipacm_nat_ioctl(ctx->ipa, cmd, (unsigned long)arg, arg, ptr_size);
	return ret == -ENOIOCTLCMD ? -EOPNOTSUPP : ret;
}

static long ipa_ipacm_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return ipa_ipacm_ioctl_arg(file, cmd, (void __user *)arg, sizeof(void *));
}

#ifdef CONFIG_COMPAT
static long ipa_ipacm_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return ipa_ipacm_ioctl_arg(file, cmd, compat_ptr(arg), sizeof(compat_uptr_t));
}
#endif

static const struct file_operations ipa_ipacm_fops = {
	.owner = THIS_MODULE,
	.open = ipa_ipacm_open,
	.release = ipa_ipacm_release,
	.read = ipa_ipacm_read,
	.write = ipa_ipacm_write,
	.poll = ipa_ipacm_poll,
	.unlocked_ioctl = ipa_ipacm_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ipa_ipacm_compat_ioctl,
#endif
};

static int ipa_teth_bridge_open(struct inode *inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static long ipa_teth_bridge_ioctl(struct file *file, unsigned int cmd,
				  unsigned long arg)
{
	return -ENOIOCTLCMD;
}

static const struct file_operations ipa_teth_bridge_fops = {
	.owner = THIS_MODULE,
	.open = ipa_teth_bridge_open,
	.unlocked_ioctl = ipa_teth_bridge_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ipa_teth_bridge_ioctl,
#endif
};

int ipa_ipacm_start(struct ipa *ipa)
{
	struct ipa_ipacm *ctx __free(ipa_ipacm_put) = NULL;
	struct ipa_ipacm *active;
	int ret;

	if (!ipa->wdi2 || !oneplus_sm8150_machine())
		return 0;
	guard(mutex)(&ipa_ipacm_device_lock);
	active = rcu_dereference_protected(ipa_ipacm_device,
					   lockdep_is_held(&ipa_ipacm_device_lock));
	if (active) {
		if (active->misc.parent != ipa->dev)
			return -EBUSY;
		if (!ipa->ipacm_nat && READ_ONCE(ipa->setup_complete)) {
			ret = ipa_ipacm_nat_start(ipa);
			if (ret)
				dev_warn(ipa->dev,
					 "Unable to publish IPA IPv4 NAT control: %pe\n",
					 ERR_PTR(ret));
		}
		return 0;
	}
	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	kref_init(&ctx->ref);
	mutex_init(&ctx->lock);
	ctx->ipa = ipa;
	ctx->setup_result = -EINPROGRESS;
	mutex_init(&ctx->read_lock);
	INIT_LIST_HEAD(&ctx->interfaces);
	INIT_LIST_HEAD(&ctx->wlan_clients);
	skb_queue_head_init(&ctx->events);
	init_waitqueue_head(&ctx->wait);
	ctx->misc.minor = MISC_DYNAMIC_MINOR;
	ctx->misc.name = "ipa";
	ctx->misc.fops = &ipa_ipacm_fops;
	ctx->misc.parent = get_device(ipa->dev);
	ctx->misc.mode = 0660;
	ctx->teth_misc.minor = MISC_DYNAMIC_MINOR;
	ctx->teth_misc.name = "ipa_tethering_bridge";
	ctx->teth_misc.fops = &ipa_teth_bridge_fops;
	ctx->teth_misc.parent = ctx->misc.parent;
	ctx->teth_misc.mode = 0600;
	/* Publish the context before the first write can start its worker. */
	guard(mutex)(&ctx->lock);
	ret = misc_register(&ctx->misc);
	if (ret)
		return ret;
	ret = misc_register(&ctx->teth_misc);
	if (ret) {
		misc_deregister(&ctx->misc);
		return ret;
	}
	ctx->teth_registered = true;
	WRITE_ONCE(ipa->ipacm_misc_registered, true);
	if (READ_ONCE(ipa->setup_complete)) {
		ret = ipa_ipacm_nat_start(ipa);
		if (ret)
			dev_warn(ipa->dev,
				 "Unable to publish IPA IPv4 NAT control: %pe\n",
				 ERR_PTR(ret));
	}
	rcu_assign_pointer(ipa_ipacm_device, no_free_ptr(ctx));
	return 0;
}

void ipa_ipacm_setup_done(struct ipa *ipa, int result)
{
	struct ipa_ipacm *ctx __free(ipa_ipacm_put) = ipa_ipacm_get(ipa->dev);

	if (!ctx)
		return;
	scoped_guard(mutex, &ctx->lock) {
		if (ctx->ipa != ipa)
			return;
		if (result == -ENOENT)
			ctx->fw_requested = false;
		WRITE_ONCE(ctx->setup_result, result);
	}
	wake_up_interruptible(&ctx->wait);
}

void ipa_ipacm_stop(struct ipa *ipa)
{
	struct ipa_ipacm *ctx __free(ipa_ipacm_put) = NULL;
	struct ipa_ipacm *active;

	scoped_guard(mutex, &ipa_ipacm_device_lock) {
		active = rcu_dereference_protected(ipa_ipacm_device,
						   lockdep_is_held(&ipa_ipacm_device_lock));
		if (active && active->misc.parent == ipa->dev) {
			ctx = active;
			RCU_INIT_POINTER(ipa_ipacm_device, NULL);
			scoped_guard(mutex, &ctx->lock) {
				ctx->ipa = NULL;
				WRITE_ONCE(ctx->closed, true);
			}
			wake_up_interruptible(&ctx->wait);
			if (ctx->teth_registered) {
				misc_deregister(&ctx->teth_misc);
				ctx->teth_registered = false;
			}
			misc_deregister(&ctx->misc);
			WRITE_ONCE(ipa->ipacm_misc_registered, false);
			synchronize_rcu();
			ipa_ipacm_nat_stop(ipa);
		}
	}
}
