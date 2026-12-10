// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/netdevice.h>
#include "rmnet_config.h"
#include "rmnet_map.h"
#include "rmnet_private.h"
#include "rmnet_vnd.h"

void rmnet_map_command(struct sk_buff *skb, struct rmnet_port *port)
{
	const struct rmnet_map_header *map_header = (void *)skb->data;
	struct rmnet_map_control_command *cmd = (void *)(map_header + 1);
	unsigned int payload_len = ntohs(map_header->pkt_len);
	struct rmnet_endpoint *ep;
	u8 mux_id = map_header->mux_id;
	bool enable;

	if (payload_len < offsetof(struct rmnet_map_control_command, flow_control) +
			  (map_header->flags & MAP_PAD_LEN_MASK) ||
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
