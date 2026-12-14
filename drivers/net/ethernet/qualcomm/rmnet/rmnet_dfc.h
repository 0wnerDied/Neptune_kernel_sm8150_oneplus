/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _RMNET_DFC_H_
#define _RMNET_DFC_H_

#include <linux/netdevice.h>

struct rmnet_port;
struct tcmsg;
struct rmnet_dfc_client;

#define RMNET_DFC_DATA_QUEUES	16
#define RMNET_DFC_ACK_OFFSET	(RMNET_DFC_DATA_QUEUES - 1)
#define RMNET_DFC_TX_QUEUES	(RMNET_DFC_DATA_QUEUES + RMNET_DFC_ACK_OFFSET)
#define RMNET_DFC_CLIENTS	2
#define RMNET_DFC_FLOWS		32

#define RMNET_DFC_TCP_BIDIR	BIT(0)
#define RMNET_DFC_RAT_SWITCH	BIT(1)

enum wda_state {
	WDA_ACTIVE,
	WDA_RESUME,
	WDA_QUERY,
};

enum rmnet_dfc_flow_op {
	RMNET_DFC_CHECK_ENABLED,
	RMNET_DFC_RESET_GRANTS,
	RMNET_DFC_CHECK_RESTORED,
};

struct rmnet_dfc_flow {
	u32 mark;
	u8 family;
	u8 bearer;
	u8 queue;
};

struct rmnet_dfc_grant {
	u32 bytes;
	u32 threshold;
	u16 seq;
	u8 client;
	bool valid;
	bool ack;
	bool bidir;
	bool rat_switch;
	bool tx_off;
	bool needs_query;
};

struct rmnet_dfc_qos {
	spinlock_t lock; /* Protects grants, flows and queue stop state. */
	u32 transaction;
	struct rmnet_dfc_flow flows[RMNET_DFC_FLOWS];
	struct rmnet_dfc_grant grants[U8_MAX + 1];
	bool map_stopped;
};

#if IS_ENABLED(CONFIG_RMNET_DFC)
int rmnet_dfc_changelink(struct net_device *dev, struct rmnet_port *port,
			 const struct tcmsg *cmd, struct netlink_ext_ack *extack);
void rmnet_dfc_init(struct rmnet_port *port);
void rmnet_dfc_exit(struct rmnet_port *port);
int rmnet_wda_lookup(struct rmnet_dfc_client *client);
void rmnet_wda_activity(struct rmnet_port *port);
bool rmnet_dfc_powersave_flows(struct rmnet_port *port, enum rmnet_dfc_flow_op op);
void rmnet_dfc_map_control(struct net_device *dev, bool enable);
void rmnet_dfc_xmit(struct net_device *dev, u8 family, u32 mark, unsigned int len);
u16 rmnet_dfc_select_queue(struct net_device *dev, struct sk_buff *skb,
			   struct net_device *sb_dev);

struct rmnet_dfc_client *rmnet_dfc_client_new(struct rmnet_port *port, u32 instance,
					      u32 ep_type, u32 iface_id, u8 index);
void rmnet_dfc_client_destroy(struct rmnet_dfc_client *client);
void rmnet_dfc_grant(struct rmnet_port *port, u8 mux, u8 bearer, u8 index,
		     u32 bytes, u16 seq, bool ack, u32 flags);
void rmnet_dfc_tx_status(struct rmnet_port *port, u8 mux, u8 bearer,
			 u8 index, bool enabled);
void rmnet_dfc_client_down(struct rmnet_port *port, u8 index);
#else
static inline void rmnet_dfc_init(struct rmnet_port *port) { }
static inline void rmnet_dfc_exit(struct rmnet_port *port) { }
static inline void rmnet_wda_activity(struct rmnet_port *port) { }
#endif

#endif /* _RMNET_DFC_H_ */
