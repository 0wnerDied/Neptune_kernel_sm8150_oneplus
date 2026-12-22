// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, Sony Mobile Communications Inc.
 * Copyright (c) 2013, The Linux Foundation. All rights reserved.
 */
#include <linux/cgroup.h>
#include <linux/cred.h>
#include <linux/delay.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/netlink.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pstore_ram.h>
#include <linux/qrtr.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/rcupdate.h>
#include <linux/refcount.h>
#include <linux/sock_diag.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/termios.h>	/* For TIOCINQ/OUTQ */
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <net/sock.h>

#include "qrtr.h"

#define QRTR_PROTO_VER_1 1
#define QRTR_PROTO_VER_2 3

/* auto-bind range */
#define QRTR_MIN_EPH_SOCKET 0x4000
#define QRTR_MAX_EPH_SOCKET 0x7fff
#define QRTR_EPH_PORT_RANGE \
		XA_LIMIT(QRTR_MIN_EPH_SOCKET, QRTR_MAX_EPH_SOCKET)

#define QRTR_PORT_CTRL_LEGACY 0xffff

#define AID_VENDOR_QRTR KGIDT_INIT(2906)

/**
 * struct qrtr_hdr_v1 - (I|R)PCrouter packet header version 1
 * @version: protocol version
 * @type: packet type; one of QRTR_TYPE_*
 * @src_node_id: source node
 * @src_port_id: source port
 * @confirm_rx: boolean; whether a resume-tx packet should be send in reply
 * @size: length of packet, excluding this header
 * @dst_node_id: destination node
 * @dst_port_id: destination port
 */
struct qrtr_hdr_v1 {
	__le32 version;
	__le32 type;
	__le32 src_node_id;
	__le32 src_port_id;
	__le32 confirm_rx;
	__le32 size;
	__le32 dst_node_id;
	__le32 dst_port_id;
} __packed;

/**
 * struct qrtr_hdr_v2 - (I|R)PCrouter packet header later versions
 * @version: protocol version
 * @type: packet type; one of QRTR_TYPE_*
 * @flags: bitmask of QRTR_FLAGS_*
 * @optlen: length of optional header data
 * @size: length of packet, excluding this header and optlen
 * @src_node_id: source node
 * @src_port_id: source port
 * @dst_node_id: destination node
 * @dst_port_id: destination port
 */
struct qrtr_hdr_v2 {
	u8 version;
	u8 type;
	u8 flags;
	u8 optlen;
	__le32 size;
	__le16 src_node_id;
	__le16 src_port_id;
	__le16 dst_node_id;
	__le16 dst_port_id;
};

#define QRTR_FLAGS_CONFIRM_RX	BIT(0)

struct qrtr_cb {
	u32 src_node;
	u32 src_port;
	u32 dst_node;
	u32 dst_port;

	u8 type;
	u8 confirm_rx;
	bool nonblock;
	u32 cookie[2];
};

#define QRTR_HDR_MAX_SIZE max_t(size_t, sizeof(struct qrtr_hdr_v1), \
					sizeof(struct qrtr_hdr_v2))

enum qrtr_del_scope {
	QRTR_DEL_LOCAL,
	QRTR_DEL_NODE,
	QRTR_DEL_ALL,
};

struct qrtr_sock {
	/* WARNING: sk must be the first member */
	struct sock sk;
	struct sockaddr_qrtr us;
	struct sockaddr_qrtr peer;
	struct pid *owner_pid;
	bool passive_ctrl;
	enum qrtr_del_scope del_scope;
	unsigned int del_node;
};

#define QRTR_WAKEUP_RING_SIZE	32

struct qrtr_wakeup_event {
	u64 ts_ns;
	u32 src_node;
	u32 src_port;
	u32 dst_port;
	u32 type;
};

static struct qrtr_wakeup_event qrtr_wakeup_ring[QRTR_WAKEUP_RING_SIZE];
static atomic_t qrtr_wakeup_seq = ATOMIC_INIT(0);
#ifdef CONFIG_SYSFS
static bool qrtr_wakeup_sysfs_created;
#endif

static void qrtr_record_wakeup(const struct qrtr_cb *cb)
{
	struct qrtr_wakeup_event *ev;
	unsigned int idx;

	if (likely(pm_suspend_target_state == PM_SUSPEND_ON))
		return;

	idx = (unsigned int)atomic_fetch_inc_relaxed(&qrtr_wakeup_seq) &
	      (QRTR_WAKEUP_RING_SIZE - 1);
	ev = &qrtr_wakeup_ring[idx];
	WRITE_ONCE(ev->ts_ns, ktime_get_boottime_ns());
	WRITE_ONCE(ev->src_node, cb->src_node);
	WRITE_ONCE(ev->src_port, cb->src_port);
	WRITE_ONCE(ev->dst_port, cb->dst_port);
	WRITE_ONCE(ev->type, cb->type);
}

#ifdef CONFIG_SYSFS
static ssize_t qrtr_wakeup_stats_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	unsigned int total = (unsigned int)atomic_read(&qrtr_wakeup_seq);
	unsigned int count = min_t(unsigned int, total, QRTR_WAKEUP_RING_SIZE);
	unsigned int start = total - count;
	unsigned int i;
	int len = 0;

	len += sysfs_emit_at(buf, len, "total_wakeups: %u\n", total);
	for (i = 0; i < count; i++) {
		unsigned int idx = (start + i) & (QRTR_WAKEUP_RING_SIZE - 1);
		const struct qrtr_wakeup_event *ev = &qrtr_wakeup_ring[idx];

		len += sysfs_emit_at(buf, len,
				     "ts_ns=%llu src_node=%u src_port=%u dst_port=%u type=%u\n",
				     READ_ONCE(ev->ts_ns),
				     READ_ONCE(ev->src_node),
				     READ_ONCE(ev->src_port),
				     READ_ONCE(ev->dst_port),
				     READ_ONCE(ev->type));
	}

	return len;
}

static struct kobj_attribute qrtr_wakeup_stats_attr =
	__ATTR_RO(qrtr_wakeup_stats);
#endif

static inline struct qrtr_sock *qrtr_sk(struct sock *sk)
{
	BUILD_BUG_ON(offsetof(struct qrtr_sock, sk) != 0);
	return container_of(sk, struct qrtr_sock, sk);
}

static unsigned int qrtr_local_nid = 1;

/* for node ids */
static RADIX_TREE(qrtr_nodes, GFP_ATOMIC);
static DEFINE_SPINLOCK(qrtr_nodes_lock);
/* broadcast list */
static LIST_HEAD(qrtr_all_nodes);
/* lock for qrtr_all_nodes and node reference */
static DEFINE_MUTEX(qrtr_node_lock);

static unsigned int boot_trace_service;
module_param(boot_trace_service, uint, 0444);
MODULE_PARM_DESC(boot_trace_service, "Record early QMI headers for this service in ramoops");

static ushort boot_pause_request;
module_param(boot_pause_request, ushort, 0444);
MODULE_PARM_DESC(boot_pause_request, "Pause once before a traced QMI request for one second");

/* local port allocation management */
static DEFINE_XARRAY_ALLOC(qrtr_ports);

/**
 * struct qrtr_node - endpoint node
 * @ep_lock: lock for endpoint management and callbacks
 * @ep: endpoint
 * @ref: reference count for node
 * @nid: node id
 * @qrtr_tx_flow: xarray of qrtr_tx_flow, keyed by node << 32 | port
 * @qrtr_tx_lock: lock for qrtr_tx_flow inserts
 * @trace_addr: last remote address announcing the selected boot service
 * @hello_sent: hello packet send successful
 * @hello_rcvd: remote has sent a hello packet
 * @rx_queue: receive queue
 * @item: list item for broadcast list
 * @say_hello: delayed work for sending hello packet
 * @rcu: RCU head for deferred node freeing
 */
struct qrtr_node {
	struct mutex ep_lock;
	struct qrtr_endpoint *ep;
	struct kref ref;
	unsigned int nid;

	struct xarray qrtr_tx_flow;
	struct mutex qrtr_tx_lock; /* for qrtr_tx_flow */

	atomic64_t trace_addr;
	bool hello_sent;
	bool hello_rcvd;

	struct sk_buff_head rx_queue;
	struct list_head item;
	struct delayed_work say_hello;
	struct rcu_head rcu;
};

/**
 * struct qrtr_tx_flow - tx flow control
 * @resume_tx: waiters for a resume tx from the remote
 * @notify: Android datagrams to deliver on resume, lock protects flow state
 * @pending: number of packets sent since the last resume
 * @generation: changes when the remote port goes away
 * @tx_failed: indicates that a message with confirm_rx flag was lost
 */
struct qrtr_tx_flow {
	struct wait_queue_head resume_tx;
	struct sk_buff_head notify;
	int pending;
	u32 generation;
	bool tx_failed;
};

enum qrtr_tx_event {
	QRTR_TX_RESUME,
	QRTR_TX_RETRY,
	QRTR_TX_CLOSE,
};

#define QRTR_TX_FLOW_HIGH	10
#define QRTR_TX_FLOW_LOW	5

static int qrtr_local_enqueue(struct qrtr_node *node, struct sk_buff *skb,
			      int type, struct sockaddr_qrtr *from,
			      struct sockaddr_qrtr *to);
static int qrtr_bcast_enqueue(struct qrtr_node *node, struct sk_buff *skb,
			      int type, struct sockaddr_qrtr *from,
			      struct sockaddr_qrtr *to);
static struct qrtr_sock *qrtr_port_lookup(int port);
static void qrtr_port_put(struct qrtr_sock *ipc);

/* Release node resources and free the node.
 *
 * Do not call directly, use qrtr_node_release.  To be used with
 * kref_put_mutex.  As such, the node mutex is expected to be locked on call.
 */
static void __qrtr_node_release(struct kref *kref)
{
	struct qrtr_node *node = container_of(kref, struct qrtr_node, ref);
	struct radix_tree_iter iter;
	struct qrtr_tx_flow *flow;
	unsigned long flags;
	void __rcu **slot;
	unsigned long index;

	spin_lock_irqsave(&qrtr_nodes_lock, flags);
	/* If the node is a bridge for other nodes, there are possibly
	 * multiple entries pointing to our released node, delete them all.
	 */
	radix_tree_for_each_slot(slot, &qrtr_nodes, &iter, 0) {
		if (rcu_access_pointer(*slot) == node)
			radix_tree_iter_delete(&qrtr_nodes, &iter, slot);
	}
	spin_unlock_irqrestore(&qrtr_nodes_lock, flags);

	list_del(&node->item);
	mutex_unlock(&qrtr_node_lock);

	cancel_delayed_work_sync(&node->say_hello);

	skb_queue_purge(&node->rx_queue);

	/* Free tx flow counters */
	xa_for_each(&node->qrtr_tx_flow, index, flow) {
		skb_queue_purge(&flow->notify);
		kfree(flow);
	}
	xa_destroy(&node->qrtr_tx_flow);
	kfree_rcu(node, rcu);
}

/* Decrement reference to node and release as necessary. */
static void qrtr_node_release(struct qrtr_node *node)
{
	if (!node)
		return;
	kref_put_mutex(&node->ref, __qrtr_node_release, &qrtr_node_lock);
}

static void qrtr_tx_update(struct qrtr_node *node, u32 dest_node, u32 dest_port,
			   enum qrtr_tx_event event)
{
	unsigned long key = (u64)dest_node << 32 | dest_port;
	struct qrtr_tx_flow *flow = xa_load(&node->qrtr_tx_flow, key);
	struct sk_buff_head notify;
	struct sk_buff *skb;
	unsigned long flags;

	if (!flow)
		return;

	__skb_queue_head_init(&notify);
	spin_lock_irqsave(&flow->notify.lock, flags);
	if (event == QRTR_TX_CLOSE)
		flow->generation++;
	if (event != QRTR_TX_RETRY)
		flow->pending = 0;
	flow->tx_failed = event == QRTR_TX_RETRY;
	skb_queue_splice_init(&flow->notify, &notify);
	spin_unlock_irqrestore(&flow->notify.lock, flags);
	wake_up_interruptible_all(&flow->resume_tx);

	if (event == QRTR_TX_CLOSE) {
		__skb_queue_purge(&notify);
		return;
	}

	while ((skb = __skb_dequeue(&notify))) {
		struct qrtr_cb *cb = (void *)skb->cb;
		struct qrtr_sock *ipc = qrtr_port_lookup(cb->dst_port);

		if (!ipc || sock_diag_check_cookie(&ipc->sk, cb->cookie) ||
		    sock_queue_rcv_skb(&ipc->sk, skb))
			kfree_skb(skb);
		if (ipc)
			qrtr_port_put(ipc);
	}
}

/* Android QMI retries on an empty datagram from the congested peer. */
static int qrtr_tx_notify(struct qrtr_tx_flow *flow, struct sock *sk,
			  const struct sockaddr_qrtr *to)
{
	u32 port = qrtr_sk(sk)->us.sq_port;
	struct sk_buff *skb;
	struct qrtr_cb *cb;

	if (sk->sk_kern_sock || !oneplus_sm8150_machine())
		return -EAGAIN;

	/* Keep one notification per port without pinning a closed socket. */
	skb_queue_walk(&flow->notify, skb) {
		cb = (void *)skb->cb;
		if (cb->dst_port == port) {
			sock_diag_save_cookie(sk, cb->cookie);
			return -EAGAIN;
		}
	}

	skb = alloc_skb(0, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;

	cb = (void *)skb->cb;
	cb->src_node = to->sq_node;
	cb->src_port = to->sq_port;
	cb->dst_port = port;
	sock_diag_save_cookie(sk, cb->cookie);
	__skb_queue_tail(&flow->notify, skb);
	return -EAGAIN;
}

/**
 * qrtr_tx_wait() - flow control for outgoing packets
 * @node:	qrtr_node that the packet is to be send to
 * @to:		destination address
 * @skb:	outgoing packet
 * @type:	type of message
 *
 * The flow control scheme is based around the low and high "watermarks". When
 * the low watermark is passed the confirm_rx flag is set on the outgoing
 * message, which will trigger the remote to send a control message of the type
 * QRTR_TYPE_RESUME_TX to reset the counter. If the high watermark is hit
 * further transmision should be paused.
 *
 * Return: 1 if confirm_rx should be set, 0 otherwise or errno failure
 */
static int qrtr_tx_wait(struct qrtr_node *node, const struct sockaddr_qrtr *to,
			struct sk_buff *skb, int type)
{
	unsigned long key = (u64)to->sq_node << 32 | to->sq_port;
	const struct qrtr_cb *cb = (void *)skb->cb;
	struct qrtr_tx_flow *flow;
	int confirm_rx = 0;
	u32 generation;
	long timeout;

	/* Never set confirm_rx on non-data packets */
	if (type != QRTR_TYPE_DATA)
		return 0;

	flow = xa_load(&node->qrtr_tx_flow, key);
	if (!flow) {
		mutex_lock(&node->qrtr_tx_lock);
		flow = xa_load(&node->qrtr_tx_flow, key);
		if (!flow) {
			flow = kzalloc_obj(*flow);
			if (flow) {
				init_waitqueue_head(&flow->resume_tx);
				skb_queue_head_init(&flow->notify);
				if (xa_err(xa_store(&node->qrtr_tx_flow, key, flow,
						    GFP_KERNEL))) {
					kfree(flow);
					flow = NULL;
				}
			}
		}
		mutex_unlock(&node->qrtr_tx_lock);
	}

	/* Set confirm_rx if we where unable to find and allocate a flow */
	if (!flow)
		return 1;

	timeout = sock_sndtimeo(skb->sk, cb->nonblock);
	spin_lock_irq(&flow->notify.lock);
	generation = flow->generation;
	timeout = wait_event_interruptible_lock_irq_timeout(flow->resume_tx,
							    flow->pending < QRTR_TX_FLOW_HIGH ||
							    flow->generation != generation ||
							    flow->tx_failed || !READ_ONCE(node->ep),
							    flow->notify.lock, timeout);
	if (timeout < 0) {
		confirm_rx = timeout;
	} else if (flow->generation != generation || !READ_ONCE(node->ep)) {
		confirm_rx = -EPIPE;
	} else if (!timeout) {
		confirm_rx = qrtr_tx_notify(flow, skb->sk, to);
	} else if (flow->tx_failed) {
		flow->tx_failed = 0;
		confirm_rx = 1;
	} else {
		flow->pending++;
		confirm_rx = flow->pending == QRTR_TX_FLOW_LOW;
	}
	spin_unlock_irq(&flow->notify.lock);

	return confirm_rx;
}

static u64 qrtr_trace_addr(u32 nid, u32 port)
{
	return (u64)nid << 32 | port;
}

static void qrtr_pause_request(struct qrtr_node *node, const struct sk_buff *skb,
			       const struct sockaddr_qrtr *addr)
{
	static atomic_t paused = ATOMIC_INIT(0);
	struct qmi_header hdr;

	if (!node || !addr->sq_port ||
	    atomic64_read(&node->trace_addr) != qrtr_trace_addr(addr->sq_node, addr->sq_port))
		return;
	if (skb_copy_bits(skb, 0, &hdr, sizeof(hdr)) || hdr.type != QMI_REQUEST ||
	    le16_to_cpu(hdr.msg_id) != boot_pause_request ||
	    skb->len != sizeof(hdr) + le16_to_cpu(hdr.msg_len))
		return;
	if (atomic_xchg(&paused, 1))
		return;

	ramoops_boot_progress("QRTR pause id=%#x\n", boot_pause_request);
	msleep(1000);
	ramoops_boot_progress("QRTR resume id=%#x\n", boot_pause_request);
}

/* Only record the shape of the calibration report, never its values. */
static void qrtr_trace_wlfw_cal(const struct sk_buff *skb, unsigned int len)
{
	u8 report[28];
	unsigned int off = 0;
	int count = -1;
	bool xo = false;

	if (len > sizeof(report) || skb_copy_bits(skb, sizeof(struct qmi_header), report, len))
		return;
	while (len - off >= 3) {
		u8 type = report[off];
		u16 size = get_unaligned_le16(report + off + 1);

		off += 3;
		if (size > len - off)
			return;
		if (type == 1 && size && size == 1 + 4 * report[off])
			count = report[off];
		if (type == 0x10 && size == 1)
			xo = true;
		if (type != 1 && type != 0x10)
			ramoops_boot_progress("WLFW CAL_REPORT tag=%#x size=%u\n", type, size);
		off += size;
	}

	if (off == len && count >= 0)
		ramoops_boot_progress("WLFW CAL_REPORT count=%d xo_present=%u\n", count, xo);
}

static bool qrtr_trace_qmi(struct qrtr_node *node, const struct sk_buff *skb,
			   u32 nid, u32 port, const char *direction)
{
	struct qmi_header hdr;
	u8 status[7];

	if (!port || atomic64_read(&node->trace_addr) != qrtr_trace_addr(nid, port))
		return false;
	if (skb_copy_bits(skb, 0, &hdr, sizeof(hdr)) ||
	    skb->len != sizeof(hdr) + le16_to_cpu(hdr.msg_len))
		return false;

	if (boot_trace_service == 69 && hdr.type == QMI_REQUEST &&
	    le16_to_cpu(hdr.msg_id) == 0x26)
		qrtr_trace_wlfw_cal(skb, le16_to_cpu(hdr.msg_len));

	/* A standalone QMI result TLV contains two little-endian words. */
	if (hdr.type == QMI_RESPONSE && le16_to_cpu(hdr.msg_len) == sizeof(status) &&
	    !skb_copy_bits(skb, sizeof(hdr), status, sizeof(status)) &&
	    status[0] == 2 && get_unaligned_le16(status + 1) == 4) {
		ramoops_boot_progress("QRTR %s txn=%u id=%#x result=%u error=%u\n", direction,
				      le16_to_cpu(hdr.txn_id), le16_to_cpu(hdr.msg_id),
				      get_unaligned_le16(status + 3),
				      get_unaligned_le16(status + 5));
		return true;
	}

	ramoops_boot_progress("QRTR %s type=%u txn=%u id=%#x len=%u\n", direction, hdr.type,
			      le16_to_cpu(hdr.txn_id), le16_to_cpu(hdr.msg_id),
			      le16_to_cpu(hdr.msg_len));
	return true;
}

/* Pass an outgoing packet socket buffer to the endpoint driver. */
static int qrtr_node_enqueue(struct qrtr_node *node, struct sk_buff *skb,
			     int type, struct sockaddr_qrtr *from,
			     struct sockaddr_qrtr *to)
{
	struct qrtr_hdr_v1 *hdr;
	size_t len = skb->len;
	int rc, confirm_rx;
	bool trace = false;

	if (unlikely(!READ_ONCE(node->hello_sent) && type != QRTR_TYPE_HELLO)) {
		mutex_lock(&node->ep_lock);
		if (!node->hello_sent) {
			mutex_unlock(&node->ep_lock);
			kfree_skb(skb);
			return -EAGAIN;
		}
		mutex_unlock(&node->ep_lock);
	}

	if (unlikely(boot_trace_service) && type == QRTR_TYPE_DATA)
		trace = qrtr_trace_qmi(node, skb, to->sq_node, to->sq_port, "tx");

	confirm_rx = qrtr_tx_wait(node, to, skb, type);
	if (confirm_rx < 0) {
		kfree_skb(skb);
		return confirm_rx;
	}

	hdr = skb_push(skb, sizeof(*hdr));
	hdr->version = cpu_to_le32(QRTR_PROTO_VER_1);
	hdr->type = cpu_to_le32(type);
	hdr->src_node_id = cpu_to_le32(from->sq_node);
	hdr->src_port_id = cpu_to_le32(from->sq_port);
	if (to->sq_port == QRTR_PORT_CTRL) {
		hdr->dst_node_id = cpu_to_le32(READ_ONCE(node->nid));
		hdr->dst_port_id = cpu_to_le32(QRTR_PORT_CTRL);
	} else {
		hdr->dst_node_id = cpu_to_le32(to->sq_node);
		hdr->dst_port_id = cpu_to_le32(to->sq_port);
	}

	hdr->size = cpu_to_le32(len);
	hdr->confirm_rx = cpu_to_le32(!!confirm_rx);

	rc = skb_put_padto(skb, ALIGN(len, 4) + sizeof(*hdr));

	if (!rc) {
		mutex_lock(&node->ep_lock);
		rc = -ENODEV;
		if (node->ep)
			rc = node->ep->xmit(node->ep, skb);
		else
			kfree_skb(skb);
		if (!rc && type == QRTR_TYPE_HELLO)
			WRITE_ONCE(node->hello_sent, true);
		mutex_unlock(&node->ep_lock);
	}
	if (trace)
		ramoops_boot_progress("QRTR sent len=%zu rc=%d\n", len, rc);

	/* Need to ensure that a subsequent message carries the otherwise lost
	 * confirm_rx flag if we dropped this one */
	if (rc && confirm_rx)
		qrtr_tx_update(node, to->sq_node, to->sq_port, QRTR_TX_RETRY);

	if (rc == -EAGAIN && type == QRTR_TYPE_HELLO)
		schedule_delayed_work(&node->say_hello, msecs_to_jiffies(100));

	return rc;
}

/* Lookup node by id.
 *
 * callers must release with qrtr_node_release()
 */
static struct qrtr_node *qrtr_node_lookup(unsigned int nid)
{
	struct qrtr_node *node;

	rcu_read_lock();
	node = radix_tree_lookup(&qrtr_nodes, nid);
	if (node && !kref_get_unless_zero(&node->ref))
		node = NULL;
	rcu_read_unlock();

	return node;
}

/* Assign node id to node.
 *
 * This is mostly useful for automatic node id assignment, based on
 * the source id in the incoming packet.
 */
static void qrtr_node_assign(struct qrtr_node *node, unsigned int nid)
{
	unsigned long flags;

	if (nid == QRTR_EP_NID_AUTO)
		return;

	if (likely(READ_ONCE(node->nid) == nid))
		return;

	spin_lock_irqsave(&qrtr_nodes_lock, flags);
	radix_tree_insert(&qrtr_nodes, nid, node);
	if (node->nid == QRTR_EP_NID_AUTO)
		WRITE_ONCE(node->nid, nid);
	spin_unlock_irqrestore(&qrtr_nodes_lock, flags);
}

/**
 * qrtr_endpoint_post() - post incoming data
 * @ep: endpoint handle
 * @data: data pointer
 * @len: size of data in bytes
 *
 * Return: 0 on success; negative error code on failure
 */
int qrtr_endpoint_post(struct qrtr_endpoint *ep, const void *data, size_t len)
{
	struct qrtr_node *node = ep->node;
	const struct qrtr_hdr_v1 *v1;
	const struct qrtr_hdr_v2 *v2;
	struct qrtr_sock *ipc;
	struct sk_buff *skb;
	struct qrtr_cb *cb;
	size_t size;
	unsigned int ver;
	size_t hdrlen;

	if (len == 0 || len & 3)
		return -EINVAL;

	skb = __netdev_alloc_skb(NULL, len, GFP_ATOMIC | __GFP_NOWARN);
	if (!skb)
		return -ENOMEM;

	cb = (struct qrtr_cb *)skb->cb;

	/* Version field in v1 is little endian, so this works for both cases */
	ver = *(u8*)data;

	switch (ver) {
	case QRTR_PROTO_VER_1:
		if (len < sizeof(*v1))
			goto err;
		v1 = data;
		hdrlen = sizeof(*v1);

		cb->type = le32_to_cpu(v1->type);
		cb->src_node = le32_to_cpu(v1->src_node_id);
		cb->src_port = le32_to_cpu(v1->src_port_id);
		cb->confirm_rx = !!le32_to_cpu(v1->confirm_rx);
		cb->dst_node = le32_to_cpu(v1->dst_node_id);
		cb->dst_port = le32_to_cpu(v1->dst_port_id);

		size = le32_to_cpu(v1->size);
		break;
	case QRTR_PROTO_VER_2:
		if (len < sizeof(*v2))
			goto err;
		v2 = data;
		hdrlen = sizeof(*v2) + v2->optlen;

		cb->type = v2->type;
		cb->confirm_rx = !!(v2->flags & QRTR_FLAGS_CONFIRM_RX);
		cb->src_node = le16_to_cpu(v2->src_node_id);
		cb->src_port = le16_to_cpu(v2->src_port_id);
		cb->dst_node = le16_to_cpu(v2->dst_node_id);
		cb->dst_port = le16_to_cpu(v2->dst_port_id);

		if (cb->src_port == (u16)QRTR_PORT_CTRL)
			cb->src_port = QRTR_PORT_CTRL;
		if (cb->dst_port == (u16)QRTR_PORT_CTRL)
			cb->dst_port = QRTR_PORT_CTRL;

		size = le32_to_cpu(v2->size);
		break;
	default:
		pr_err("qrtr: Invalid version %d\n", ver);
		goto err;
	}

	if (cb->dst_port == QRTR_PORT_CTRL_LEGACY)
		cb->dst_port = QRTR_PORT_CTRL;

	if (!size || size > len || len != ALIGN(size, 4) + hdrlen)
		goto err;

	if ((cb->type == QRTR_TYPE_NEW_SERVER ||
	     cb->type == QRTR_TYPE_RESUME_TX) &&
	    size < sizeof(struct qrtr_ctrl_pkt))
		goto err;

	if (cb->dst_port != QRTR_PORT_CTRL && cb->type != QRTR_TYPE_DATA &&
	    cb->type != QRTR_TYPE_RESUME_TX)
		goto err;

	qrtr_record_wakeup(cb);

	skb_put_data(skb, data + hdrlen, size);

	qrtr_node_assign(node, cb->src_node);

	if (cb->type == QRTR_TYPE_NEW_SERVER) {
		/* Remote node endpoint can bridge other distant nodes */
		const struct qrtr_ctrl_pkt *pkt;

		pkt = data + hdrlen;
		qrtr_node_assign(node, le32_to_cpu(pkt->server.node));
		if (unlikely(boot_trace_service) &&
		    le32_to_cpu(pkt->server.service) == boot_trace_service) {
			u32 nid = le32_to_cpu(pkt->server.node);
			u32 port = le32_to_cpu(pkt->server.port);

			atomic64_set(&node->trace_addr, qrtr_trace_addr(nid, port));
		}
	} else if (unlikely(boot_trace_service) && cb->type == QRTR_TYPE_DATA) {
		qrtr_trace_qmi(node, skb, cb->src_node, cb->src_port, "rx");
	}

	if (cb->type == QRTR_TYPE_HELLO) {
		const struct qrtr_ctrl_pkt *pkt = (void *)skb->data;

		/* Pairs with smp_load_acquire() in qrtr_hello_work() */
		smp_store_release(&node->hello_rcvd, true);

		/*
		 * The name service cannot announce anything on this link
		 * until our HELLO succeeds. Let the existing replay deliver
		 * a direct peer's greeting once the transport is ready.
		 * Keep bridged packets and RX confirmations on the normal path.
		 */
		if (!READ_ONCE(node->hello_sent) && !cb->confirm_rx &&
		    cb->src_node == READ_ONCE(node->nid) && cb->src_port == QRTR_PORT_CTRL &&
		    size >= sizeof(pkt->cmd) && pkt->cmd == cpu_to_le32(QRTR_TYPE_HELLO)) {
			mod_delayed_work(system_percpu_wq, &node->say_hello, 0);
			consume_skb(skb);
			return 0;
		}
	}

	if (cb->type == QRTR_TYPE_DEL_SERVER || cb->type == QRTR_TYPE_DEL_CLIENT) {
		const struct qrtr_ctrl_pkt *pkt = (void *)skb->data;
		bool server = cb->type == QRTR_TYPE_DEL_SERVER;
		u32 nid, port;

		if (size < (server ? sizeof(*pkt) : offsetofend(struct qrtr_ctrl_pkt, client)) ||
		    pkt->cmd != cpu_to_le32(cb->type))
			goto err;
		nid = le32_to_cpu(server ? pkt->server.node : pkt->client.node);
		port = le32_to_cpu(server ? pkt->server.port : pkt->client.port);
		if (nid == cb->src_node)
			qrtr_tx_update(node, nid, port, QRTR_TX_CLOSE);
	}

	if (cb->type == QRTR_TYPE_RESUME_TX) {
		const struct qrtr_ctrl_pkt *pkt = (void *)skb->data;

		qrtr_tx_update(node, le32_to_cpu(pkt->client.node),
			       le32_to_cpu(pkt->client.port), QRTR_TX_RESUME);
		consume_skb(skb);
	} else {
		ipc = qrtr_port_lookup(cb->dst_port);
		if (!ipc)
			goto err;

		if ((cb->type == QRTR_TYPE_NEW_SERVER ||
		     cb->type == QRTR_TYPE_DEL_SERVER) &&
		    pid_is_cgroup_frozen(ipc->owner_pid)) {
			qrtr_port_put(ipc);
			consume_skb(skb);
			return 0;
		}

		if (sock_queue_rcv_skb(&ipc->sk, skb)) {
			qrtr_port_put(ipc);
			goto err;
		}

		qrtr_port_put(ipc);
	}

	return 0;

err:
	kfree_skb(skb);
	return -EINVAL;

}
EXPORT_SYMBOL_GPL(qrtr_endpoint_post);

/**
 * qrtr_alloc_ctrl_packet() - allocate control packet skb
 * @pkt: reference to qrtr_ctrl_pkt pointer
 * @flags: the type of memory to allocate
 *
 * Returns newly allocated sk_buff, or NULL on failure
 *
 * This function allocates a sk_buff large enough to carry a qrtr_ctrl_pkt and
 * on success returns a reference to the control packet in @pkt.
 */
static struct sk_buff *qrtr_alloc_ctrl_packet(struct qrtr_ctrl_pkt **pkt,
					      gfp_t flags)
{
	const int pkt_len = sizeof(struct qrtr_ctrl_pkt);
	struct sk_buff *skb;

	skb = alloc_skb(QRTR_HDR_MAX_SIZE + pkt_len, flags);
	if (!skb)
		return NULL;

	skb_reserve(skb, QRTR_HDR_MAX_SIZE);
	*pkt = skb_put_zero(skb, pkt_len);

	return skb;
}

static void qrtr_hello_work(struct work_struct *work)
{
	struct sockaddr_qrtr from = {AF_QIPCRTR, 0, QRTR_PORT_CTRL};
	struct sockaddr_qrtr to = {AF_QIPCRTR, 0, QRTR_PORT_CTRL};
	struct qrtr_ctrl_pkt *pkt;
	struct qrtr_node *node;
	struct qrtr_sock *ctrl;
	struct sk_buff *skb;
	bool hello_sent;
	int rc = 0;

	node = container_of(to_delayed_work(work), struct qrtr_node, say_hello);

	/* NS must be bound before we can send; retry with backoff if not ready */
	ctrl = qrtr_port_lookup(QRTR_PORT_CTRL);
	if (!ctrl) {
		schedule_delayed_work(&node->say_hello, msecs_to_jiffies(100));
		return;
	}

	mutex_lock(&node->ep_lock);
	hello_sent = node->hello_sent;
	mutex_unlock(&node->ep_lock);

	from.sq_node = qrtr_local_nid;
	if (!hello_sent) {
		skb = qrtr_alloc_ctrl_packet(&pkt, GFP_KERNEL);
		if (!skb)
			goto retry;

		pkt->cmd = cpu_to_le32(QRTR_TYPE_HELLO);
		to.sq_node = node->nid;
		if (qrtr_node_enqueue(node, skb, QRTR_TYPE_HELLO, &from, &to))
			goto out;
	}

	/* Pairs with smp_store_release() in qrtr_endpoint_post() */
	if (!smp_load_acquire(&node->hello_rcvd))
		goto out;

	skb = qrtr_alloc_ctrl_packet(&pkt, GFP_KERNEL);
	if (!skb)
		goto retry;

	pkt->cmd = cpu_to_le32(QRTR_TYPE_HELLO);
	to.sq_node = READ_ONCE(node->nid);

	mutex_lock(&node->ep_lock);
	if (node->ep)
		rc = qrtr_local_enqueue(NULL, skb, QRTR_TYPE_HELLO, &to, &from);
	else
		kfree_skb(skb);
	mutex_unlock(&node->ep_lock);
	if (!rc)
		goto out;

retry:
	schedule_delayed_work(&node->say_hello, msecs_to_jiffies(100));
out:
	qrtr_port_put(ctrl);
}

/* Trigger the HELLO handshake after the remote has been reset, eg on resume */
void qrtr_endpoint_hello(struct qrtr_endpoint *ep)
{
	struct qrtr_node *node = ep->node;

	mutex_lock(&node->ep_lock);
	WRITE_ONCE(node->hello_sent, false);
	mutex_unlock(&node->ep_lock);

	schedule_delayed_work(&node->say_hello, 0);
}
EXPORT_SYMBOL_GPL(qrtr_endpoint_hello);

/**
 * qrtr_endpoint_register() - register a new endpoint
 * @ep: endpoint to register
 * @nid: desired node id; may be QRTR_EP_NID_AUTO for auto-assignment
 * Return: 0 on success; negative error code on failure
 *
 * The specified endpoint must have the xmit function pointer set on call.
 */
int qrtr_endpoint_register(struct qrtr_endpoint *ep, unsigned int nid)
{
	struct qrtr_node *node;

	if (!ep || !ep->xmit)
		return -EINVAL;

	node = kzalloc_obj(*node);
	if (!node)
		return -ENOMEM;

	kref_init(&node->ref);
	mutex_init(&node->ep_lock);
	skb_queue_head_init(&node->rx_queue);
	node->nid = QRTR_EP_NID_AUTO;
	node->ep = ep;

	node->hello_sent = false;
	INIT_DELAYED_WORK(&node->say_hello, qrtr_hello_work);

	xa_init(&node->qrtr_tx_flow);
	mutex_init(&node->qrtr_tx_lock);

	qrtr_node_assign(node, nid);

	mutex_lock(&qrtr_node_lock);
	list_add(&node->item, &qrtr_all_nodes);
	mutex_unlock(&qrtr_node_lock);
	ep->node = node;

	/* Initiate HELLO handshake from the core layer */
	schedule_delayed_work(&node->say_hello, 0);

	return 0;
}
EXPORT_SYMBOL_GPL(qrtr_endpoint_register);

/**
 * qrtr_endpoint_unregister - unregister endpoint
 * @ep: endpoint to unregister
 */
void qrtr_endpoint_unregister(struct qrtr_endpoint *ep)
{
	struct qrtr_node *node = ep->node;
	struct sockaddr_qrtr src = {AF_QIPCRTR, node->nid, QRTR_PORT_CTRL};
	struct sockaddr_qrtr dst = {AF_QIPCRTR, qrtr_local_nid, QRTR_PORT_CTRL};
	struct radix_tree_iter iter;
	struct qrtr_ctrl_pkt *pkt;
	struct qrtr_tx_flow *flow;
	struct sk_buff *skb;
	unsigned long flags;
	unsigned long index;
	void __rcu **slot;

	mutex_lock(&node->ep_lock);
	WRITE_ONCE(node->ep, NULL);
	mutex_unlock(&node->ep_lock);

	/* Notify the local controller about the event */
	spin_lock_irqsave(&qrtr_nodes_lock, flags);
	radix_tree_for_each_slot(slot, &qrtr_nodes, &iter, 0) {
		if (rcu_access_pointer(*slot) != node)
			continue;
		src.sq_node = iter.index;
		skb = qrtr_alloc_ctrl_packet(&pkt, GFP_ATOMIC);
		if (skb) {
			pkt->cmd = cpu_to_le32(QRTR_TYPE_BYE);
			qrtr_local_enqueue(NULL, skb, QRTR_TYPE_BYE, &src, &dst);
		}
	}
	spin_unlock_irqrestore(&qrtr_nodes_lock, flags);

	/* Wake up any transmitters waiting for resume-tx from the node */
	mutex_lock(&node->qrtr_tx_lock);
	xa_for_each(&node->qrtr_tx_flow, index, flow)
		wake_up_interruptible_all(&flow->resume_tx);
	mutex_unlock(&node->qrtr_tx_lock);

	qrtr_node_release(node);
	ep->node = NULL;
}
EXPORT_SYMBOL_GPL(qrtr_endpoint_unregister);

/* RCU keeps the socket storage alive while we try to pin the port. */
static bool qrtr_port_try_get(struct qrtr_sock *ipc)
{
	return !sock_flag(&ipc->sk, SOCK_DEAD) &&
	       refcount_inc_not_zero(&ipc->sk.sk_refcnt);
}

/* Lookup socket by port.
 *
 * Callers must release with qrtr_port_put()
 */
static struct qrtr_sock *qrtr_port_lookup(int port)
{
	struct qrtr_sock *ipc;

	if (port == QRTR_PORT_CTRL)
		port = 0;

	rcu_read_lock();
	ipc = xa_load(&qrtr_ports, port);
	if (ipc && !qrtr_port_try_get(ipc))
		ipc = NULL;
	rcu_read_unlock();

	return ipc;
}

/* Release acquired socket. */
static void qrtr_port_put(struct qrtr_sock *ipc)
{
	sock_put(&ipc->sk);
}

/* The socket lock serializes sends, rebind and port removal. */
static void qrtr_note_peer(struct qrtr_sock *ipc, struct qrtr_node *node,
			   const struct sockaddr_qrtr *to, const struct sk_buff *skb)
{
	__le32 cmd;
	unsigned int nid;

	if (ipc->del_scope == QRTR_DEL_ALL)
		return;

	/* A local server announcement can be forwarded to every edge. */
	if (to->sq_node == QRTR_NODE_BCAST ||
	    (to->sq_port == QRTR_PORT_CTRL &&
	     !skb_copy_bits(skb, 0, &cmd, sizeof(cmd)) &&
	     le32_to_cpu(cmd) == QRTR_TYPE_NEW_SERVER)) {
		ipc->del_scope = QRTR_DEL_ALL;
		return;
	}

	if (!node)
		return;

	nid = READ_ONCE(node->nid);
	if (ipc->del_scope == QRTR_DEL_LOCAL) {
		ipc->del_node = nid;
		ipc->del_scope = QRTR_DEL_NODE;
	} else if (ipc->del_node != nid) {
		ipc->del_scope = QRTR_DEL_ALL;
	}
}

static void qrtr_send_del_client(struct qrtr_sock *ipc, struct sk_buff *skb,
				 struct sockaddr_qrtr *to)
{
	struct qrtr_node *node;
	struct sk_buff *copy;

	if (ipc->del_scope == QRTR_DEL_ALL) {
		qrtr_bcast_enqueue(NULL, skb, QRTR_TYPE_DEL_CLIENT, &ipc->us, to);
		return;
	}

	if (ipc->del_scope == QRTR_DEL_NODE) {
		node = qrtr_node_lookup(ipc->del_node);
		if (node) {
			copy = pskb_copy(skb, GFP_KERNEL);
			if (copy) {
				skb_set_owner_w(copy, &ipc->sk);
				qrtr_node_enqueue(node, copy, QRTR_TYPE_DEL_CLIENT, &ipc->us, to);
			}
			qrtr_node_release(node);
		}
	}

	qrtr_local_enqueue(NULL, skb, QRTR_TYPE_DEL_CLIENT, &ipc->us, to);
}

/* Remove port assignment. */
static void qrtr_port_remove(struct qrtr_sock *ipc)
{
	struct qrtr_ctrl_pkt *pkt;
	struct sk_buff *skb;
	int port = ipc->us.sq_port;
	struct sockaddr_qrtr to;

	if (ipc->passive_ctrl)
		return;

	to.sq_family = AF_QIPCRTR;
	to.sq_node = QRTR_NODE_BCAST;
	to.sq_port = QRTR_PORT_CTRL;

	skb = qrtr_alloc_ctrl_packet(&pkt, GFP_KERNEL);
	if (skb) {
		pkt->cmd = cpu_to_le32(QRTR_TYPE_DEL_CLIENT);
		pkt->client.node = cpu_to_le32(ipc->us.sq_node);
		pkt->client.port = cpu_to_le32(ipc->us.sq_port);

		skb_set_owner_w(skb, &ipc->sk);
		qrtr_send_del_client(ipc, skb, &to);
	}

	if (port == QRTR_PORT_CTRL)
		port = 0;

	xa_erase(&qrtr_ports, port);
	__sock_put(&ipc->sk);
}

/* Assign port number to socket.
 *
 * Specify port in the integer pointed to by port, and it will be adjusted
 * on return as necesssary.
 *
 * Port may be:
 *   0: Assign ephemeral port in [QRTR_MIN_EPH_SOCKET, QRTR_MAX_EPH_SOCKET]
 *   <QRTR_MIN_EPH_SOCKET: Specified; requires CAP_NET_ADMIN
 *   >QRTR_MIN_EPH_SOCKET: Specified; available to all
 */
static int qrtr_port_assign(struct qrtr_sock *ipc, int *port, bool *passive)
{
	int rc;

	*passive = false;

	if (!*port) {
		rc = xa_alloc(&qrtr_ports, port, ipc, QRTR_EPH_PORT_RANGE,
				GFP_KERNEL);
	} else if (*port == QRTR_PORT_CTRL && in_egroup_p(AID_VENDOR_QRTR) &&
		   xa_load(&qrtr_ports, 0)) {
		*passive = true;
		return 0;
	} else if (*port < QRTR_MIN_EPH_SOCKET && !capable(CAP_NET_ADMIN)) {
		rc = -EACCES;
	} else if (*port == QRTR_PORT_CTRL) {
		rc = xa_insert(&qrtr_ports, 0, ipc, GFP_KERNEL);
		if (rc == -EBUSY) {
			pr_info_once("qrtr: control port active, binding passive standby socket\n");
			*passive = true;
			return 0;
		}
	} else {
		rc = xa_insert(&qrtr_ports, *port, ipc, GFP_KERNEL);
	}

	if (rc == -EBUSY)
		return -EADDRINUSE;
	else if (rc < 0)
		return rc;

	sock_hold(&ipc->sk);

	return 0;
}

/* Reset all non-control ports */
static void qrtr_reset_ports(void)
{
	struct qrtr_sock *ipc;
	unsigned long index;

	rcu_read_lock();
	xa_for_each_start(&qrtr_ports, index, ipc, 1) {
		if (!qrtr_port_try_get(ipc))
			continue;
		ipc->sk.sk_err = ENETRESET;
		sk_error_report(&ipc->sk);
		qrtr_port_put(ipc);
	}
	rcu_read_unlock();
}

/* Bind socket to address.
 *
 * Socket should be locked upon call.
 */
static int __qrtr_bind(struct socket *sock,
		       const struct sockaddr_qrtr *addr, int zapped)
{
	struct qrtr_sock *ipc = qrtr_sk(sock->sk);
	struct sock *sk = sock->sk;
	bool passive;
	int port;
	int rc;

	/* rebinding ok */
	if (!zapped && addr->sq_port == ipc->us.sq_port)
		return 0;

	port = addr->sq_port;
	rc = qrtr_port_assign(ipc, &port, &passive);
	if (rc)
		return rc;

	/* unbind previous, if any */
	if (!zapped)
		qrtr_port_remove(ipc);
	ipc->us.sq_port = port;
	ipc->passive_ctrl = passive;
	ipc->del_scope = oneplus_sm8150_machine() && port != QRTR_PORT_CTRL ?
			 QRTR_DEL_LOCAL : QRTR_DEL_ALL;

	sock_reset_flag(sk, SOCK_ZAPPED);

	/* Notify all open ports about the new controller */
	if (port == QRTR_PORT_CTRL && !passive)
		qrtr_reset_ports();

	return 0;
}

/* Auto bind to an ephemeral port. */
static int qrtr_autobind(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct sockaddr_qrtr addr;

	if (!sock_flag(sk, SOCK_ZAPPED))
		return 0;

	addr.sq_family = AF_QIPCRTR;
	addr.sq_node = qrtr_local_nid;
	addr.sq_port = 0;

	return __qrtr_bind(sock, &addr, 1);
}

/* Bind socket to specified sockaddr. */
static int qrtr_bind(struct socket *sock, struct sockaddr_unsized *saddr, int len)
{
	DECLARE_SOCKADDR(struct sockaddr_qrtr *, addr, saddr);
	struct qrtr_sock *ipc = qrtr_sk(sock->sk);
	struct sock *sk = sock->sk;
	int rc;

	if (len < sizeof(*addr) || addr->sq_family != AF_QIPCRTR)
		return -EINVAL;

	if (addr->sq_node != ipc->us.sq_node)
		return -EINVAL;

	lock_sock(sk);
	rc = __qrtr_bind(sock, addr, sock_flag(sk, SOCK_ZAPPED));
	release_sock(sk);

	return rc;
}

/* Queue packet to local peer socket. */
static int qrtr_local_enqueue(struct qrtr_node *node, struct sk_buff *skb,
			      int type, struct sockaddr_qrtr *from,
			      struct sockaddr_qrtr *to)
{
	struct qrtr_sock *ipc;
	struct qrtr_cb *cb;

	ipc = qrtr_port_lookup(to->sq_port);
	if (!ipc || &ipc->sk == skb->sk) { /* do not send to self */
		if (ipc)
			qrtr_port_put(ipc);
		kfree_skb(skb);
		return -ENODEV;
	}

	if ((type == QRTR_TYPE_NEW_SERVER || type == QRTR_TYPE_DEL_SERVER) &&
	    pid_is_cgroup_frozen(ipc->owner_pid)) {
		qrtr_port_put(ipc);
		consume_skb(skb);
		return 0;
	}

	cb = (struct qrtr_cb *)skb->cb;
	cb->src_node = from->sq_node;
	cb->src_port = from->sq_port;

	if (sock_queue_rcv_skb(&ipc->sk, skb)) {
		qrtr_port_put(ipc);
		kfree_skb(skb);
		return -ENOSPC;
	}

	qrtr_port_put(ipc);

	return 0;
}

/*
 * A reference pins both the node and its list entry. Take the next
 * reference before dropping the cursor, so a sleeping transport never
 * holds up endpoint registration or teardown on a different link.
 */
static struct qrtr_node *qrtr_bcast_next(struct qrtr_node *cursor)
{
	struct list_head *pos;
	struct qrtr_node *next = NULL;

	mutex_lock(&qrtr_node_lock);
	pos = cursor ? cursor->item.next : qrtr_all_nodes.next;
	if (pos != &qrtr_all_nodes) {
		next = list_entry(pos, struct qrtr_node, item);
		kref_get(&next->ref);
	}
	mutex_unlock(&qrtr_node_lock);
	qrtr_node_release(cursor);

	return next;
}

/* Queue packet for broadcast. */
static int qrtr_bcast_enqueue(struct qrtr_node *node, struct sk_buff *skb,
			      int type, struct sockaddr_qrtr *from,
			      struct sockaddr_qrtr *to)
{
	struct sk_buff *skbn;

	for (node = qrtr_bcast_next(NULL); node; node = qrtr_bcast_next(node)) {
		/* Skip nodes with no assigned node ID yet. */
		if (READ_ONCE(node->nid) == QRTR_EP_NID_AUTO)
			continue;
		skbn = pskb_copy(skb, GFP_KERNEL);
		if (!skbn) {
			qrtr_node_release(node);
			break;
		}
		skb_set_owner_w(skbn, skb->sk);
		qrtr_node_enqueue(node, skbn, type, from, to);
	}

	qrtr_local_enqueue(NULL, skb, type, from, to);

	return 0;
}

static int qrtr_sendmsg(struct socket *sock, struct msghdr *msg, size_t len)
{
	DECLARE_SOCKADDR(struct sockaddr_qrtr *, addr, msg->msg_name);
	int (*enqueue_fn)(struct qrtr_node *, struct sk_buff *, int,
			  struct sockaddr_qrtr *, struct sockaddr_qrtr *);
	__le32 qrtr_type = cpu_to_le32(QRTR_TYPE_DATA);
	struct qrtr_sock *ipc = qrtr_sk(sock->sk);
	struct sock *sk = sock->sk;
	struct qrtr_node *node;
	struct sk_buff *skb;
	size_t plen;
	u32 type;
	int rc;

	if (msg->msg_flags & ~(MSG_DONTWAIT))
		return -EINVAL;

	if (len > 65535)
		return -EMSGSIZE;

	lock_sock(sk);

	if (addr) {
		if (msg->msg_namelen < sizeof(*addr)) {
			release_sock(sk);
			return -EINVAL;
		}

		if (addr->sq_family != AF_QIPCRTR) {
			release_sock(sk);
			return -EINVAL;
		}

		rc = qrtr_autobind(sock);
		if (rc) {
			release_sock(sk);
			return rc;
		}
	} else if (sk->sk_state == TCP_ESTABLISHED) {
		addr = &ipc->peer;
	} else {
		release_sock(sk);
		return -ENOTCONN;
	}

	if (ipc->passive_ctrl) {
		rc = len < 4 ? -EINVAL : (int)len;
		release_sock(sk);
		return rc;
	}

	node = NULL;
	if (addr->sq_node == QRTR_NODE_BCAST) {
		if (addr->sq_port != QRTR_PORT_CTRL &&
		    qrtr_local_nid != QRTR_NODE_BCAST) {
			release_sock(sk);
			return -ENOTCONN;
		}
		enqueue_fn = qrtr_bcast_enqueue;
	} else if (addr->sq_node == ipc->us.sq_node) {
		enqueue_fn = qrtr_local_enqueue;
	} else {
		node = qrtr_node_lookup(addr->sq_node);
		if (!node) {
			release_sock(sk);
			return -ECONNRESET;
		}
		enqueue_fn = qrtr_node_enqueue;
	}

	plen = (len + 3) & ~3;
	skb = sock_alloc_send_skb(sk, plen + QRTR_HDR_MAX_SIZE,
				  msg->msg_flags & MSG_DONTWAIT, &rc);
	if (!skb) {
		rc = -ENOMEM;
		goto out_node;
	}

	skb_reserve(skb, QRTR_HDR_MAX_SIZE);

	rc = memcpy_from_msg(skb_put(skb, len), msg, len);
	if (rc) {
		kfree_skb(skb);
		goto out_node;
	}

	if (ipc->us.sq_port == QRTR_PORT_CTRL) {
		if (len < 4) {
			rc = -EINVAL;
			kfree_skb(skb);
			goto out_node;
		}

		/* control messages already require the type as 'command' */
		skb_copy_bits(skb, 0, &qrtr_type, 4);
	}

	((struct qrtr_cb *)skb->cb)->nonblock = msg->msg_flags & MSG_DONTWAIT;
	type = le32_to_cpu(qrtr_type);
	/* Keep the endpoint and its receive path available during the pause. */
	if (unlikely(boot_pause_request && boot_trace_service) && type == QRTR_TYPE_DATA)
		qrtr_pause_request(node, skb, addr);
	qrtr_note_peer(ipc, node, addr, skb);
	rc = enqueue_fn(node, skb, type, &ipc->us, addr);
	if (rc >= 0)
		rc = len;

out_node:
	qrtr_node_release(node);
	release_sock(sk);

	return rc;
}

static int qrtr_send_resume_tx(struct qrtr_cb *cb)
{
	struct sockaddr_qrtr remote = { AF_QIPCRTR, cb->src_node, cb->src_port };
	struct sockaddr_qrtr local = { AF_QIPCRTR, cb->dst_node, cb->dst_port };
	struct qrtr_ctrl_pkt *pkt;
	struct qrtr_node *node;
	struct sk_buff *skb;
	int ret;

	node = qrtr_node_lookup(remote.sq_node);
	if (!node)
		return -EINVAL;

	skb = qrtr_alloc_ctrl_packet(&pkt, GFP_KERNEL);
	if (!skb) {
		qrtr_node_release(node);
		return -ENOMEM;
	}

	pkt->cmd = cpu_to_le32(QRTR_TYPE_RESUME_TX);
	pkt->client.node = cpu_to_le32(cb->dst_node);
	pkt->client.port = cpu_to_le32(cb->dst_port);

	ret = qrtr_node_enqueue(node, skb, QRTR_TYPE_RESUME_TX, &local, &remote);

	qrtr_node_release(node);

	return ret;
}

static int qrtr_recvmsg(struct socket *sock, struct msghdr *msg,
			size_t size, int flags)
{
	DECLARE_SOCKADDR(struct sockaddr_qrtr *, addr, msg->msg_name);
	struct sock *sk = sock->sk;
	struct sk_buff *skb;
	struct qrtr_cb *cb;
	int copied, rc;

	lock_sock(sk);

	if (sock_flag(sk, SOCK_ZAPPED)) {
		release_sock(sk);
		return -EADDRNOTAVAIL;
	}

	skb = skb_recv_datagram(sk, flags, &rc);
	if (!skb) {
		release_sock(sk);
		return rc;
	}
	cb = (struct qrtr_cb *)skb->cb;

	copied = skb->len;
	if (copied > size) {
		copied = size;
		msg->msg_flags |= MSG_TRUNC;
	}

	rc = skb_copy_datagram_msg(skb, 0, msg, copied);
	if (rc < 0)
		goto out;
	rc = copied;

	if (addr) {
		/* There is an anonymous 2-byte hole after sq_family,
		 * make sure to clear it.
		 */
		memset(addr, 0, sizeof(*addr));

		addr->sq_family = AF_QIPCRTR;
		addr->sq_node = cb->src_node;
		addr->sq_port = cb->src_port;
		msg->msg_namelen = sizeof(*addr);
	}

out:
	if (cb->confirm_rx)
		qrtr_send_resume_tx(cb);

	skb_free_datagram(sk, skb);
	release_sock(sk);

	return rc;
}

static int qrtr_connect(struct socket *sock, struct sockaddr_unsized *saddr,
			int len, int flags)
{
	DECLARE_SOCKADDR(struct sockaddr_qrtr *, addr, saddr);
	struct qrtr_sock *ipc = qrtr_sk(sock->sk);
	struct sock *sk = sock->sk;
	int rc;

	if (len < sizeof(*addr) || addr->sq_family != AF_QIPCRTR)
		return -EINVAL;

	lock_sock(sk);

	sk->sk_state = TCP_CLOSE;
	sock->state = SS_UNCONNECTED;

	rc = qrtr_autobind(sock);
	if (rc) {
		release_sock(sk);
		return rc;
	}

	ipc->peer = *addr;
	sock->state = SS_CONNECTED;
	sk->sk_state = TCP_ESTABLISHED;

	release_sock(sk);

	return 0;
}

static int qrtr_getname(struct socket *sock, struct sockaddr *saddr,
			int peer)
{
	struct qrtr_sock *ipc = qrtr_sk(sock->sk);
	struct sockaddr_qrtr qaddr;
	struct sock *sk = sock->sk;

	lock_sock(sk);
	if (peer) {
		if (sk->sk_state != TCP_ESTABLISHED) {
			release_sock(sk);
			return -ENOTCONN;
		}

		qaddr = ipc->peer;
	} else {
		qaddr = ipc->us;
	}
	release_sock(sk);

	qaddr.sq_family = AF_QIPCRTR;

	memcpy(saddr, &qaddr, sizeof(qaddr));

	return sizeof(qaddr);
}

static int qrtr_ioctl(struct socket *sock, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	struct qrtr_sock *ipc = qrtr_sk(sock->sk);
	struct sock *sk = sock->sk;
	struct sockaddr_qrtr *sq;
	struct sk_buff *skb;
	struct ifreq ifr;
	long len = 0;
	int rc = 0;

	lock_sock(sk);

	switch (cmd) {
	case TIOCOUTQ:
		len = sk->sk_sndbuf - sk_wmem_alloc_get(sk);
		if (len < 0)
			len = 0;
		rc = put_user(len, (int __user *)argp);
		break;
	case TIOCINQ:
		skb = skb_peek(&sk->sk_receive_queue);
		if (skb)
			len = skb->len;
		rc = put_user(len, (int __user *)argp);
		break;
	case SIOCGIFADDR:
		if (get_user_ifreq(&ifr, NULL, argp)) {
			rc = -EFAULT;
			break;
		}

		sq = (struct sockaddr_qrtr *)&ifr.ifr_addr;
		*sq = ipc->us;
		if (put_user_ifreq(&ifr, argp)) {
			rc = -EFAULT;
			break;
		}
		break;
	case SIOCADDRT:
	case SIOCDELRT:
	case SIOCSIFADDR:
	case SIOCGIFDSTADDR:
	case SIOCSIFDSTADDR:
	case SIOCGIFBRDADDR:
	case SIOCSIFBRDADDR:
	case SIOCGIFNETMASK:
	case SIOCSIFNETMASK:
		rc = -EINVAL;
		break;
	default:
		rc = -ENOIOCTLCMD;
		break;
	}

	release_sock(sk);

	return rc;
}

static void qrtr_sock_destruct(struct sock *sk)
{
	struct qrtr_sock *ipc = qrtr_sk(sk);

	/* A receiver holding a port reference can enqueue during close. */
	skb_queue_purge(&sk->sk_receive_queue);
	put_pid(ipc->owner_pid);
	ipc->owner_pid = NULL;
}

static int qrtr_release(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct qrtr_sock *ipc;

	if (!sk)
		return 0;

	lock_sock(sk);

	ipc = qrtr_sk(sk);
	sk->sk_shutdown = SHUTDOWN_MASK;
	if (!sock_flag(sk, SOCK_DEAD))
		sk->sk_state_change(sk);

	sock_set_flag(sk, SOCK_DEAD);
	sock_orphan(sk);
	sock->sk = NULL;

	if (!sock_flag(sk, SOCK_ZAPPED))
		qrtr_port_remove(ipc);

	skb_queue_purge(&sk->sk_receive_queue);

	release_sock(sk);
	sock_put(sk);

	return 0;
}

static const struct proto_ops qrtr_proto_ops = {
	.owner		= THIS_MODULE,
	.family		= AF_QIPCRTR,
	.bind		= qrtr_bind,
	.connect	= qrtr_connect,
	.socketpair	= sock_no_socketpair,
	.accept		= sock_no_accept,
	.listen		= sock_no_listen,
	.sendmsg	= qrtr_sendmsg,
	.recvmsg	= qrtr_recvmsg,
	.getname	= qrtr_getname,
	.ioctl		= qrtr_ioctl,
	.gettstamp	= sock_gettstamp,
	.poll		= datagram_poll,
	.shutdown	= sock_no_shutdown,
	.release	= qrtr_release,
	.mmap		= sock_no_mmap,
};

static struct proto qrtr_proto = {
	.name		= "QIPCRTR",
	.owner		= THIS_MODULE,
	.obj_size	= sizeof(struct qrtr_sock),
};

static int qrtr_create(struct net *net, struct socket *sock,
		       int protocol, int kern)
{
	struct qrtr_sock *ipc;
	struct sock *sk;

	if (sock->type != SOCK_DGRAM)
		return -EPROTOTYPE;

	/* QRTR keeps its port and node state in module-global variables that
	 * are not partitioned per network namespace, and the in-kernel name
	 * service only operates in init_net. Confine the family to init_net so
	 * a socket in another namespace cannot reach the global control plane.
	 */
	if (!net_eq(net, &init_net))
		return -EAFNOSUPPORT;

	sk = sk_alloc(net, AF_QIPCRTR, GFP_KERNEL, &qrtr_proto, kern);
	if (!sk)
		return -ENOMEM;

	sock_set_flag(sk, SOCK_ZAPPED);

	sock_init_data(sock, sk);
	sock_set_flag(sk, SOCK_RCU_FREE);
	sk->sk_destruct = qrtr_sock_destruct;
	sock->ops = &qrtr_proto_ops;

	ipc = qrtr_sk(sk);
	ipc->us.sq_family = AF_QIPCRTR;
	ipc->us.sq_node = qrtr_local_nid;
	ipc->us.sq_port = 0;
	ipc->owner_pid = kern ? NULL : get_pid(task_tgid(current));

	return 0;
}

static const struct net_proto_family qrtr_family = {
	.owner	= THIS_MODULE,
	.family	= AF_QIPCRTR,
	.create	= qrtr_create,
};

static void qrtr_unregister_family(void)
{
	sock_unregister(qrtr_family.family);
	/* Drain the name service socket destructor before freeing the slab. */
	rcu_barrier();
}

static int __init qrtr_proto_init(void)
{
	int rc;

	rc = proto_register(&qrtr_proto, 1);
	if (rc)
		return rc;

	rc = sock_register(&qrtr_family);
	if (rc)
		goto err_proto;

	rc = qrtr_ns_init();
	if (rc)
		goto err_sock;

#ifdef CONFIG_SYSFS
	if (!sysfs_create_file(kernel_kobj, &qrtr_wakeup_stats_attr.attr))
		qrtr_wakeup_sysfs_created = true;
#endif

	return 0;

err_sock:
	qrtr_unregister_family();
err_proto:
	proto_unregister(&qrtr_proto);
	return rc;
}
postcore_initcall(qrtr_proto_init);

static void __exit qrtr_proto_fini(void)
{
#ifdef CONFIG_SYSFS
	if (qrtr_wakeup_sysfs_created) {
		sysfs_remove_file(kernel_kobj, &qrtr_wakeup_stats_attr.attr);
		qrtr_wakeup_sysfs_created = false;
	}
#endif
	qrtr_ns_remove();
	qrtr_unregister_family();
	proto_unregister(&qrtr_proto);
}
module_exit(qrtr_proto_fini);

MODULE_DESCRIPTION("Qualcomm IPC-router driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS_NETPROTO(PF_QIPCRTR);
