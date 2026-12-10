// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/netdevice.h>
#include <linux/unaligned.h>
#include "rmnet_config.h"
#include "rmnet_map.h"
#include "rmnet_private.h"
#include "rmnet_vnd.h"

struct rmnet_map_dl_marker_start {
	__le32 seq;
	__le32 bytes;
	__le32 packets;
	__le32 flows;
};

#define RMNET_MAP_DL_MARKER_FLOW_SIZE 16

static bool rmnet_map_dl_marker(struct rmnet_port *port,
				const struct rmnet_map_control_command *cmd,
				unsigned int len)
{
	const struct rmnet_map_dl_marker_start *start = (void *)cmd->data;

	switch (cmd->command_name) {
	case RMNET_MAP_COMMAND_FLOW_START:
		if (len >= sizeof(*start) &&
		    get_unaligned_le32(&start->flows) <=
		    (len - sizeof(*start)) / RMNET_MAP_DL_MARKER_FLOW_SIZE)
			atomic_inc(&port->dl_batch);
		return true;
	case RMNET_MAP_COMMAND_FLOW_END:
		if (len >= sizeof(__le32))
			atomic_inc(&port->dl_batch);
		return true;
	default:
		return false;
	}
}

void rmnet_map_command(struct sk_buff *skb, struct rmnet_port *port)
{
	const struct rmnet_map_header *map_header = (void *)skb->data;
	struct rmnet_map_control_command *cmd = (void *)(map_header + 1);
	unsigned int payload_len = ntohs(map_header->pkt_len);
	unsigned int cmd_len = offsetof(struct rmnet_map_control_command, data);
	unsigned int pad = map_header->flags & MAP_PAD_LEN_MASK;
	u32 data_format = READ_ONCE(port->data_format);
	struct rmnet_endpoint *ep;
	u8 mux_id = map_header->mux_id;
	bool enable;

	if (payload_len < cmd_len + pad)
		goto drop;

	if ((data_format & RMNET_DL_MARKER_FLAGS) &&
	    rmnet_map_dl_marker(port, cmd, payload_len - cmd_len - pad)) {
		consume_skb(skb);
		return;
	}

	if (!(data_format & RMNET_FLAGS_INGRESS_MAP_COMMANDS) ||
	    cmd->cmd_type != RMNET_MAP_COMMAND_REQUEST ||
	    mux_id >= RMNET_MAX_LOGICAL_EP)
		goto drop;

	switch (cmd->command_name) {
	case RMNET_MAP_COMMAND_FLOW_ENABLE:
		enable = true;
		break;
	case RMNET_MAP_COMMAND_FLOW_DISABLE:
		enable = false;
		break;
	default:
		goto drop;
	}

	ep = rmnet_get_endpoint(port, mux_id);
	if (!ep || rmnet_vnd_do_flow_control(ep->egress_dev, enable))
		goto drop;

	if (skb_cow_head(skb, 0))
		goto drop;

	cmd = (void *)(skb->data + sizeof(*map_header));
	cmd->cmd_type = RMNET_MAP_COMMAND_ACK;
	skb_trim(skb, sizeof(*map_header) + payload_len);
	skb->protocol = htons(ETH_P_MAP);
	dev_queue_xmit(skb);
	return;

drop:
	kfree_skb(skb);
}
