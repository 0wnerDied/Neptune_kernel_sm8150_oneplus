// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 * Dynamic flow control for the standalone mode of Qualcomm MSM modems.
 */
#include <linux/if_ether.h>
#include <linux/if_rmnet.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/rtnetlink.h>
#include <net/ip.h>
#include <net/ndisc.h>
#include <net/net_namespace.h>
#include <net/tcp.h>
#include "rmnet_config.h"

#define RMNET_DFC_ACTIVATE	1
#define RMNET_DFC_DEACTIVATE	2
#define RMNET_DFC_SETUP		4
#define RMNET_DFC_DELETE	5
#define RMNET_DFC_MODE_MASK	GENMASK(3, 0)
#define RMNET_DFC_SA_MODE	4
#define RMNET_DFC_POWERSAVE	BIT(4)
#define RMNET_DFC_QMAP		BIT(5)

#define RMNET_DFC_ACK_CMD	4
#define RMNET_DFC_ACK_VERSION	2

enum rmnet_dfc_ack_type {
	RMNET_DFC_ACK_DISABLE = 1,
	RMNET_DFC_ACK_THRESHOLD = 2,
};

struct rmnet_dfc_ack {
	struct rmnet_map_header map;
	u8 command;
	u8 command_type;
	__be16 reserved;
	__be32 transaction;
	u8 version;
	u8 ack_type;
	__be16 sequence;
	u8 reserved2[3];
	u8 bearer;
};

static_assert(sizeof(struct rmnet_dfc_ack) == 20);

static struct rmnet_dfc_flow *
rmnet_dfc_find_flow(struct rmnet_dfc_qos *qos, u32 mark, u8 family)
{
	struct rmnet_dfc_flow *flow;

	for (flow = qos->flows; flow < qos->flows + ARRAY_SIZE(qos->flows); flow++)
		if (flow->family == family && flow->mark == mark)
			return flow;

	return NULL;
}

static void rmnet_dfc_queue_state(struct net_device *dev, unsigned int i,
				  bool stopped)
{
	struct netdev_queue *queue = netdev_get_tx_queue(dev, i);

	if (stopped)
		netif_tx_stop_queue(queue);
	else
		netif_tx_wake_queue(queue);
}

static void rmnet_dfc_update_queues(struct net_device *dev,
				    struct rmnet_dfc_qos *qos)
{
	unsigned long blocked = 0, ack_blocked = 0;
	const struct rmnet_dfc_grant *grant;
	const struct rmnet_dfc_flow *flow;
	unsigned int i;

	for (flow = qos->flows; flow < qos->flows + ARRAY_SIZE(qos->flows); flow++) {
		if (!flow->family || !flow->queue)
			continue;

		grant = &qos->grants[flow->bearer];
		if (!grant->valid || grant->bytes)
			continue;

		blocked |= BIT(flow->queue);
		if (!grant->bidir || grant->tx_off)
			ack_blocked |= BIT(flow->queue);
	}

	rmnet_dfc_queue_state(dev, 0, qos->map_stopped);
	for (i = 1; i < RMNET_DFC_DATA_QUEUES; i++) {
		rmnet_dfc_queue_state(dev, i, qos->map_stopped || (blocked & BIT(i)));
		rmnet_dfc_queue_state(dev, i + RMNET_DFC_ACK_OFFSET,
				      qos->map_stopped || (ack_blocked & BIT(i)));
	}
}

void rmnet_dfc_map_control(struct net_device *dev, bool enable)
{
	struct rmnet_priv *priv = netdev_priv(dev);
	struct rmnet_dfc_qos *qos = &priv->dfc;

	spin_lock_bh(&qos->lock);
	qos->map_stopped = !enable;
	if (dev->real_num_tx_queues == RMNET_DFC_TX_QUEUES)
		rmnet_dfc_update_queues(dev, qos);
	else
		rmnet_dfc_queue_state(dev, 0, !enable);
	spin_unlock_bh(&qos->lock);
}

static struct sk_buff *
rmnet_dfc_make_ack(struct net_device *dev, struct rmnet_dfc_qos *qos,
		   u8 mux, u8 bearer, u16 seq, enum rmnet_dfc_ack_type type)
{
	unsigned int headroom = LL_RESERVED_SPACE(dev);
	struct rmnet_dfc_ack *msg;
	struct sk_buff *skb;

	skb = alloc_skb(sizeof(*msg) + headroom, GFP_ATOMIC);
	if (!skb)
		return NULL;

	skb_reserve(skb, headroom);
	msg = skb_put_zero(skb, sizeof(*msg));
	msg->map.flags = MAP_CMD_FLAG;
	msg->map.mux_id = mux;
	msg->map.pkt_len = htons(sizeof(*msg) - sizeof(msg->map));
	msg->command = RMNET_DFC_ACK_CMD;
	msg->transaction = htonl(qos->transaction++);
	msg->version = RMNET_DFC_ACK_VERSION;
	msg->ack_type = type;
	msg->sequence = htons(seq);
	msg->bearer = bearer;
	skb->dev = dev;
	skb->protocol = htons(ETH_P_MAP);

	return skb;
}

static bool rmnet_dfc_has_bearer(struct rmnet_dfc_qos *qos, u8 bearer)
{
	const struct rmnet_dfc_flow *flow;

	for (flow = qos->flows; flow < qos->flows + ARRAY_SIZE(qos->flows); flow++)
		if (flow->family && flow->bearer == bearer)
			return true;

	return false;
}

static struct sk_buff *
rmnet_dfc_set_grant(struct rmnet_priv *priv, u8 mux, u8 bearer, u8 index,
		    u32 bytes, u16 seq, bool ack, u32 flags)
{
	struct rmnet_dfc_qos *qos = &priv->dfc;
	struct rmnet_dfc_grant *grant = &qos->grants[bearer];
	bool unchanged = grant->valid && !grant->bytes && grant->ack &&
			 grant->seq == seq && grant->client == index;

	if (flags & RMNET_DFC_RAT_SWITCH)
		grant->rat_switch = !bytes;
	else if (grant->rat_switch)
		return NULL;

	if (grant->tx_off && bytes) {
		if (grant->client == index)
			return NULL;
		grant->tx_off = false;
	}

	grant->client = index;
	grant->valid = true;
	grant->bytes = bytes;
	grant->threshold = bytes / 5;
	grant->seq = seq;
	grant->ack = ack;
	grant->needs_query = false;
	grant->bidir = flags & RMNET_DFC_TCP_BIDIR;

	if (!bytes && ack && !unchanged && rmnet_dfc_has_bearer(qos, bearer))
		return rmnet_dfc_make_ack(priv->real_dev, qos, mux, bearer, seq,
					  RMNET_DFC_ACK_DISABLE);

	return NULL;
}

void rmnet_dfc_grant(struct rmnet_port *port, u8 mux, u8 bearer, u8 index,
		     u32 bytes, u16 seq, bool ack, u32 flags)
{
	struct rmnet_endpoint *ep;
	struct sk_buff_head acks;
	struct rmnet_dfc_qos *qos;
	struct rmnet_priv *priv;
	struct sk_buff *skb;
	unsigned int i;

	if (mux >= RMNET_MAX_LOGICAL_EP)
		return;

	__skb_queue_head_init(&acks);
	rcu_read_lock();
	ep = rmnet_get_endpoint(port, mux);
	if (!ep || ep->egress_dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
		goto out;

	priv = netdev_priv(ep->egress_dev);
	qos = &priv->dfc;
	spin_lock_bh(&qos->lock);
	if (READ_ONCE(port->wda_ignore_grant)) {
		spin_unlock_bh(&qos->lock);
		goto out;
	}
	if (bearer == U8_MAX) {
		for (i = 0; i < ARRAY_SIZE(qos->grants); i++) {
			if (!qos->grants[i].valid && !rmnet_dfc_has_bearer(qos, i))
				continue;

			skb = rmnet_dfc_set_grant(priv, mux, i, index, bytes, seq, ack, flags);
			if (skb)
				__skb_queue_tail(&acks, skb);
		}
	} else {
		skb = rmnet_dfc_set_grant(priv, mux, bearer, index, bytes, seq, ack, flags);
		if (skb)
			__skb_queue_tail(&acks, skb);
	}
	rmnet_dfc_update_queues(ep->egress_dev, qos);
	spin_unlock_bh(&qos->lock);

	while ((skb = __skb_dequeue(&acks)))
		dev_queue_xmit(skb);
out:
	rcu_read_unlock();
}

void rmnet_dfc_tx_status(struct rmnet_port *port, u8 mux, u8 bearer,
			 u8 index, bool enabled)
{
	struct rmnet_dfc_grant *grant;
	struct rmnet_endpoint *ep;
	struct rmnet_dfc_qos *qos;
	struct rmnet_priv *priv;
	struct sk_buff *ack = NULL;

	if (mux >= RMNET_MAX_LOGICAL_EP)
		return;

	rcu_read_lock();
	ep = rmnet_get_endpoint(port, mux);
	if (!ep || ep->egress_dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
		goto out;

	priv = netdev_priv(ep->egress_dev);
	qos = &priv->dfc;
	grant = &qos->grants[bearer];

	spin_lock_bh(&qos->lock);
	if (grant->tx_off != !enabled) {
		grant->client = index;
		grant->valid = true;
		grant->tx_off = !enabled;
		grant->needs_query = false;
		if (!enabled) {
			grant->bytes = 0;
			grant->bidir = false;
			if (grant->ack)
				ack = rmnet_dfc_make_ack(port->dev, qos, mux, bearer,
							 grant->seq, RMNET_DFC_ACK_DISABLE);
		} else if (!grant->rat_switch && !grant->bytes) {
			grant->bytes = 1;
			grant->threshold = 0;
			grant->seq = 0;
			grant->ack = false;
		}
		rmnet_dfc_update_queues(ep->egress_dev, qos);
	}
	spin_unlock_bh(&qos->lock);

	if (ack)
		dev_queue_xmit(ack);
out:
	rcu_read_unlock();
}

bool rmnet_dfc_powersave_flows(struct rmnet_port *port, enum rmnet_dfc_flow_op op)
{
	struct rmnet_dfc_grant *grant;
	struct rmnet_endpoint *ep;
	struct rmnet_dfc_qos *qos;
	struct rmnet_priv *priv;
	unsigned int mux, i;

	guard(rcu)();
	for (mux = 0; mux < RMNET_MAX_LOGICAL_EP; mux++) {
		ep = rmnet_get_endpoint(port, mux);
		if (!ep || ep->egress_dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
			continue;

		priv = netdev_priv(ep->egress_dev);
		qos = &priv->dfc;
		guard(spinlock_bh)(&qos->lock);
		for (i = 0; i < ARRAY_SIZE(qos->grants); i++) {
			grant = &qos->grants[i];
			if (!grant->valid)
				continue;

			if (op == RMNET_DFC_CHECK_ENABLED && !grant->bytes &&
			    rmnet_dfc_has_bearer(qos, i))
				return false;
			if (op == RMNET_DFC_CHECK_RESTORED && grant->needs_query &&
			    rmnet_dfc_has_bearer(qos, i))
				return false;
			if (op != RMNET_DFC_RESET_GRANTS || grant->tx_off)
				continue;

			/* Allow one packet to wake the modem on each live bearer. */
			*grant = (struct rmnet_dfc_grant) {
				.client = grant->client,
				.valid = true,
				.bytes = 1,
				.needs_query = true,
			};
		}
		if (op == RMNET_DFC_RESET_GRANTS)
			rmnet_dfc_update_queues(ep->egress_dev, qos);
	}
	return true;
}

void rmnet_dfc_client_down(struct rmnet_port *port, u8 index)
{
	struct rmnet_endpoint *ep;
	struct rmnet_dfc_qos *qos;
	struct rmnet_priv *priv;
	unsigned int mux, i;

	rcu_read_lock();
	for (mux = 0; mux < RMNET_MAX_LOGICAL_EP; mux++) {
		ep = rmnet_get_endpoint(port, mux);
		if (!ep || ep->egress_dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
			continue;

		priv = netdev_priv(ep->egress_dev);
		qos = &priv->dfc;
		spin_lock_bh(&qos->lock);
		for (i = 0; i < ARRAY_SIZE(qos->grants); i++)
			if (qos->grants[i].valid && qos->grants[i].client == index)
				qos->grants[i] = (struct rmnet_dfc_grant){};
		rmnet_dfc_update_queues(ep->egress_dev, qos);
		spin_unlock_bh(&qos->lock);
	}
	rcu_read_unlock();
}

void rmnet_dfc_xmit(struct net_device *dev, u8 family, u32 mark, unsigned int len)
{
	struct rmnet_priv *priv = netdev_priv(dev);
	struct rmnet_dfc_qos *qos = &priv->dfc;
	struct rmnet_dfc_grant *grant;
	struct rmnet_dfc_flow *flow;
	struct sk_buff *threshold = NULL, *eod = NULL;
	u32 old_grant;

	if (dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
		return;

	spin_lock_bh(&qos->lock);
	flow = rmnet_dfc_find_flow(qos, mark, family);
	if (!flow)
		goto unlock;

	grant = &qos->grants[flow->bearer];
	if (!grant->valid || !grant->bytes)
		goto unlock;

	old_grant = grant->bytes;
	grant->bytes -= min(len, old_grant);
	if (old_grant > grant->threshold && grant->bytes <= grant->threshold)
		threshold = rmnet_dfc_make_ack(priv->real_dev, qos, priv->mux_id,
					       flow->bearer, grant->seq, RMNET_DFC_ACK_THRESHOLD);
	if (!grant->bytes) {
		rmnet_dfc_update_queues(dev, qos);
		if (grant->ack)
			eod = rmnet_dfc_make_ack(priv->real_dev, qos, priv->mux_id,
						 flow->bearer, grant->seq,
						 RMNET_DFC_ACK_DISABLE);
	}
unlock:
	spin_unlock_bh(&qos->lock);
	if (threshold)
		dev_queue_xmit(threshold);
	if (eod)
		dev_queue_xmit(eod);
}

static bool rmnet_dfc_ipv6_neighbour(const struct sk_buff *skb)
{
	struct ipv6hdr header;
	const struct ipv6hdr *ip6h;
	const u8 *type;
	u8 icmp_type;

	ip6h = skb_header_pointer(skb, 0, sizeof(header), &header);
	if (!ip6h || ip6h->nexthdr != IPPROTO_ICMPV6)
		return false;

	type = skb_header_pointer(skb, sizeof(header), sizeof(icmp_type),
				  &icmp_type);
	return type && *type >= NDISC_ROUTER_SOLICITATION &&
	       *type <= NDISC_REDIRECT;
}

static bool rmnet_dfc_pure_ack(const struct sk_buff *skb)
{
	struct tcphdr _tcp;
	const struct tcphdr *tcp;
	unsigned int offset, len;

	if (skb_is_tcp_pure_ack(skb))
		return true;

	if (skb->protocol == htons(ETH_P_IP)) {
		struct iphdr _iph;
		const struct iphdr *iph = skb_header_pointer(skb, 0, sizeof(_iph), &_iph);

		if (!iph || iph->protocol != IPPROTO_TCP || ip_is_fragment(iph))
			return false;
		offset = iph->ihl * 4;
		if (offset < sizeof(*iph) || ntohs(iph->tot_len) < offset)
			return false;
		len = ntohs(iph->tot_len) - offset;
	} else {
		struct ipv6hdr _ip6h;
		const struct ipv6hdr *ip6h = skb_header_pointer(skb, 0, sizeof(_ip6h), &_ip6h);

		if (!ip6h || ip6h->nexthdr != IPPROTO_TCP)
			return false;
		offset = sizeof(*ip6h);
		len = ntohs(ip6h->payload_len);
	}

	tcp = skb_header_pointer(skb, offset, sizeof(_tcp), &_tcp);
	return tcp && len == tcp->doff * 4 && len >= sizeof(*tcp) &&
	       (tcp_flag_word(tcp) & cpu_to_be32(0x00ff0000)) == TCP_FLAG_ACK;
}

u16 rmnet_dfc_select_queue(struct net_device *dev, struct sk_buff *skb,
			   struct net_device *sb_dev)
{
	struct rmnet_priv *priv = netdev_priv(dev);
	struct rmnet_dfc_qos *qos = &priv->dfc;
	struct rmnet_dfc_flow *flow;
	u8 family;
	u16 queue = 0;

	if (dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
		return 0;

	if (skb->protocol == htons(ETH_P_IP))
		family = AF_INET;
	else if (skb->protocol == htons(ETH_P_IPV6) &&
		 !rmnet_dfc_ipv6_neighbour(skb))
		family = AF_INET6;
	else
		return 0;

	spin_lock_bh(&qos->lock);
	flow = rmnet_dfc_find_flow(qos, skb->mark, family);
	if (flow)
		queue = flow->queue;
	spin_unlock_bh(&qos->lock);

	if (queue && rmnet_dfc_pure_ack(skb))
		queue += RMNET_DFC_ACK_OFFSET;

	return queue;
}

static int rmnet_dfc_change_flow(struct net_device *dev, const struct tcmsg *cmd)
{
	struct rmnet_priv *priv = netdev_priv(dev);
	struct rmnet_dfc_qos *qos = &priv->dfc;
	struct rmnet_dfc_flow *flow, *entry;
	int ret = 0;

	if (cmd->tcm_ifindex != AF_INET && cmd->tcm_ifindex != AF_INET6)
		return -EINVAL;

	spin_lock_bh(&qos->lock);
	flow = rmnet_dfc_find_flow(qos, cmd->tcm_parent, cmd->tcm_ifindex);
	if (cmd->tcm_family == RMNET_DFC_DEACTIVATE) {
		if (flow)
			*flow = (struct rmnet_dfc_flow){};
		goto update;
	}

	if (cmd->tcm_handle >= RMNET_DFC_DATA_QUEUES) {
		ret = -EINVAL;
		goto out;
	}

	for (entry = qos->flows; entry < qos->flows + ARRAY_SIZE(qos->flows); entry++) {
		if (entry == flow || !entry->family || !entry->queue)
			continue;
		if (entry->queue == cmd->tcm_handle && entry->bearer != cmd->tcm__pad1) {
			ret = -EBUSY;
			goto out;
		}
	}

	if (!flow)
		flow = rmnet_dfc_find_flow(qos, 0, 0);
	if (!flow) {
		ret = -ENOSPC;
		goto out;
	}

	*flow = (struct rmnet_dfc_flow) {
		.mark = cmd->tcm_parent,
		.family = cmd->tcm_ifindex,
		.bearer = cmd->tcm__pad1,
		.queue = cmd->tcm_handle,
	};

update:
	rmnet_dfc_update_queues(dev, qos);
out:
	spin_unlock_bh(&qos->lock);
	return ret;
}

int rmnet_dfc_changelink(struct net_device *dev, struct rmnet_port *port,
			 const struct tcmsg *cmd, struct netlink_ext_ack *extack)
{
	struct rmnet_dfc_client *client;
	u8 index = !!cmd->tcm_handle;

	ASSERT_RTNL();
	if (!net_eq(dev_net(port->dev), &init_net) ||
	    dev->real_num_tx_queues != RMNET_DFC_TX_QUEUES)
		return -EOPNOTSUPP;

	switch (cmd->tcm_family) {
	case RMNET_DFC_ACTIVATE:
	case RMNET_DFC_DEACTIVATE:
		return rmnet_dfc_change_flow(dev, cmd);
	case RMNET_DFC_SETUP: {
		if ((cmd->tcm_ifindex & RMNET_DFC_MODE_MASK) != RMNET_DFC_SA_MODE ||
		    (cmd->tcm_ifindex & RMNET_DFC_QMAP)) {
			NL_SET_ERR_MSG_MOD(extack, "unsupported DFC service mode");
			return -EOPNOTSUPP;
		}
		guard(mutex)(&port->dfc_lock);
		client = port->dfc_clients[index];
		if (!client) {
			client = rmnet_dfc_client_new(port, cmd->tcm_handle, cmd->tcm_info,
						      cmd->tcm_parent, index);
			if (IS_ERR(client))
				return PTR_ERR(client);
			port->dfc_clients[index] = client;
		}
		if (!index && (cmd->tcm_ifindex & RMNET_DFC_POWERSAVE))
			return rmnet_wda_lookup(client);
		return 0;
	}
	case RMNET_DFC_DELETE: {
		guard(mutex)(&port->dfc_lock);
		client = port->dfc_clients[index];
		port->dfc_clients[index] = NULL;
		rmnet_dfc_client_destroy(client);
		return 0;
	}
	default:
		NL_SET_ERR_MSG_MOD(extack, "unsupported DFC command");
		return -EOPNOTSUPP;
	}
}

void rmnet_dfc_exit(struct rmnet_port *port)
{
	int i;

	disable_delayed_work_sync(&port->wda_work);
	for (i = 0; i < ARRAY_SIZE(port->dfc_clients); i++)
		rmnet_dfc_client_destroy(port->dfc_clients[i]);
}
