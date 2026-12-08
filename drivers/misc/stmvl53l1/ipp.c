// SPDX-License-Identifier: GPL-2.0-only
#include <linux/completion.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/uidgid.h>
#include <linux/user_namespace.h>
#include <net/netlink.h>
#include <net/sock.h>

#include "stmvl53l1.h"
#include "vl53l1_platform_ipp.h"

#define STMVL53L1_IPP_TIMEOUT_MS	100
#define STMVL53L1_IPP_MAX_PAYLOAD	4096
#define STMVL53L1_ANDROID_SYSTEM_UID	1000
#define STMVL53L1_IPP_ERROR		(VL53L1_ERROR_PLATFORM_SPECIFIC_START - 1)

enum stmvl53l1_ipp_op {
	STMVL53L1_IPP_PING,
	STMVL53L1_IPP_HISTOGRAM,
	STMVL53L1_IPP_XTALK,
	STMVL53L1_IPP_AMBIENT_DMAX,
	STMVL53L1_IPP_DUAL_REFLECTANCE,
};

struct stmvl53l1_ipp_header {
	u8 device;
	u8 operation;
	s16 status;
	u32 sequence;
	u32 payload;
	u32 reserved;
};

static_assert(sizeof(struct stmvl53l1_ipp_header) == 16);

struct stmvl53l1_ipp_arg {
	void *data;
	size_t size;
	bool scalar;
};

#define STMVL53L1_IPP_BLOB(ptr) { .data = (ptr), .size = sizeof(*(ptr)) }
#define STMVL53L1_IPP_SCALAR(value) { .data = &(value), .size = sizeof(value), .scalar = true }

struct stmvl53l1_ipp_transfer {
	struct completion done;
	const struct stmvl53l1_ipp_arg *output;
	size_t num_output;
	size_t output_size;
	u32 portid;
	u32 sequence;
	u8 operation;
	int result;
};

static unsigned int netlink_protocol_type = 31;
module_param(netlink_protocol_type, uint, 0444);
MODULE_PARM_DESC(netlink_protocol_type, "ST histogram daemon netlink protocol");

static DEFINE_MUTEX(ipp_lock);
static DEFINE_SPINLOCK(ipp_peer_lock);
static struct sock *ipp_socket;
static u32 ipp_portid;
static u32 ipp_sequence;
static struct stmvl53l1_ipp_transfer *ipp_pending;

static size_t stmvl53l1_ipp_size(const struct stmvl53l1_ipp_arg *args, size_t count)
{
	size_t size = sizeof(struct stmvl53l1_ipp_header) + count * sizeof(u64);
	size_t i;

	for (i = 0; i < count; i++) {
		if (!args[i].scalar)
			size += ALIGN(args[i].size, sizeof(u64));
	}

	return size;
}

static void stmvl53l1_ipp_pack(struct stmvl53l1_ipp_header *header,
			       const struct stmvl53l1_ipp_arg *args, size_t count)
{
	u64 *slots = (void *)(header + 1);
	size_t offset = count * sizeof(*slots);
	size_t i;

	for (i = 0; i < count; i++) {
		if (args[i].scalar) {
			memcpy(&slots[i], args[i].data, args[i].size);
		} else {
			slots[i] = offset;
			memcpy((u8 *)slots + offset, args[i].data, args[i].size);
			offset += ALIGN(args[i].size, sizeof(*slots));
		}
	}
}

static int stmvl53l1_ipp_unpack(struct sk_buff *skb,
				const struct stmvl53l1_ipp_transfer *transfer)
{
	size_t offset = NLMSG_HDRLEN + sizeof(struct stmvl53l1_ipp_header) +
			transfer->num_output * sizeof(u64);
	size_t i;

	for (i = 0; i < transfer->num_output; i++) {
		const struct stmvl53l1_ipp_arg *arg = &transfer->output[i];

		if (skb_copy_bits(skb, offset, arg->data, arg->size))
			return -EBADMSG;

		offset += ALIGN(arg->size, sizeof(u64));
	}

	return 0;
}

static void stmvl53l1_ipp_receive(struct sk_buff *skb)
{
	u32 portid = NETLINK_CB(skb).portid;
	kuid_t uid = NETLINK_CB(skb).creds.uid;
	struct stmvl53l1_ipp_transfer *transfer;
	struct stmvl53l1_ipp_header header;
	struct nlmsghdr nlh;

	if (!portid || (!uid_eq(uid, GLOBAL_ROOT_UID) &&
	    !uid_eq(uid, make_kuid(&init_user_ns, STMVL53L1_ANDROID_SYSTEM_UID))))
		return;
	if (skb_copy_bits(skb, 0, &nlh, sizeof(nlh)) ||
	    skb_copy_bits(skb, NLMSG_HDRLEN, &header, sizeof(header)))
		return;

	/* The stock daemon advertises its full buffer in nlmsg_len. */
	if ((nlh.nlmsg_len != skb->len &&
	     nlh.nlmsg_len != NLMSG_LENGTH(STMVL53L1_IPP_MAX_PAYLOAD)) ||
	    header.device || header.payload < sizeof(header) ||
	    header.payload > STMVL53L1_IPP_MAX_PAYLOAD ||
	    skb->len != NLMSG_SPACE(header.payload))
		return;

	guard(spinlock_bh)(&ipp_peer_lock);
	if (header.operation == STMVL53L1_IPP_PING) {
		if (!header.sequence && !header.status && header.payload == sizeof(header))
			ipp_portid = portid;
		return;
	}

	transfer = ipp_pending;
	if (!transfer || portid != transfer->portid ||
	    header.operation != transfer->operation || header.sequence != transfer->sequence)
		return;
	if (header.payload != (header.status ? sizeof(header) : transfer->output_size))
		return;

	transfer->result = header.status ? -EIO : stmvl53l1_ipp_unpack(skb, transfer);
	ipp_pending = NULL;
	complete(&transfer->done);
}

static int stmvl53l1_ipp_notify(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct netlink_notify *notify = ptr;

	if (event != NETLINK_URELEASE || notify->net != &init_net ||
	    notify->protocol != netlink_protocol_type)
		return NOTIFY_DONE;

	guard(spinlock_bh)(&ipp_peer_lock);
	if (ipp_portid == notify->portid)
		ipp_portid = 0;
	if (ipp_pending && ipp_pending->portid == notify->portid) {
		ipp_pending->result = -EPIPE;
		complete(&ipp_pending->done);
		ipp_pending = NULL;
	}

	return NOTIFY_DONE;
}

static struct notifier_block stmvl53l1_ipp_notifier = {
	.notifier_call = stmvl53l1_ipp_notify,
};

static VL53L1_Error stmvl53l1_ipp_call(u8 operation,
		const struct stmvl53l1_ipp_arg *input, size_t num_input,
		const struct stmvl53l1_ipp_arg *output, size_t num_output)
{
	struct stmvl53l1_ipp_transfer transfer = {
		.output = output,
		.num_output = num_output,
		.output_size = stmvl53l1_ipp_size(output, num_output),
		.operation = operation,
		.result = -ETIMEDOUT,
	};
	size_t request_size = stmvl53l1_ipp_size(input, num_input);
	struct stmvl53l1_ipp_header *header;
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	int ret;

	if (request_size > STMVL53L1_IPP_MAX_PAYLOAD ||
	    transfer.output_size > STMVL53L1_IPP_MAX_PAYLOAD)
		return STMVL53L1_IPP_ERROR;

	guard(mutex)(&ipp_lock);
	skb = nlmsg_new(request_size, GFP_KERNEL);
	if (!skb)
		return STMVL53L1_IPP_ERROR;

	nlh = nlmsg_put(skb, 0, 0, NLMSG_DONE, request_size, 0);
	header = nlmsg_data(nlh);
	memset(header, 0, request_size);
	header->operation = operation;
	header->payload = request_size;
	stmvl53l1_ipp_pack(header, input, num_input);

	init_completion(&transfer.done);
	scoped_guard(spinlock_bh, &ipp_peer_lock) {
		if (!ipp_portid) {
			nlmsg_free(skb);
			return STMVL53L1_IPP_ERROR;
		}
		if (!++ipp_sequence)
			ipp_sequence++;
		transfer.portid = ipp_portid;
		transfer.sequence = ipp_sequence;
		header->sequence = transfer.sequence;
		ipp_pending = &transfer;
	}

	ret = nlmsg_unicast(ipp_socket, skb, transfer.portid);
	if (!ret)
		wait_for_completion_timeout(&transfer.done,
					    msecs_to_jiffies(STMVL53L1_IPP_TIMEOUT_MS));

	scoped_guard(spinlock_bh, &ipp_peer_lock) {
		ipp_pending = NULL;
		if (!ret)
			ret = transfer.result;
	}

	return ret ? STMVL53L1_IPP_ERROR : VL53L1_ERROR_NONE;
}

VL53L1_Error VL53L1_ipp_hist_process_data(VL53L1_DEV dev,
		VL53L1_dmax_calibration_data_t *dmax, VL53L1_hist_gen3_dmax_config_t *dmax_cfg,
		VL53L1_hist_post_process_config_t *cfg, VL53L1_histogram_bin_data_t *bins,
		VL53L1_xtalk_histogram_data_t *xtalk, VL53L1_range_results_t *result)
{
	const struct stmvl53l1_ipp_arg input[] = {
		STMVL53L1_IPP_BLOB(dmax), STMVL53L1_IPP_BLOB(dmax_cfg),
		STMVL53L1_IPP_BLOB(cfg), STMVL53L1_IPP_BLOB(bins),
		STMVL53L1_IPP_BLOB(xtalk),
	};
	const struct stmvl53l1_ipp_arg output[] = { STMVL53L1_IPP_BLOB(result) };
	VL53L1_Error status;

	status = stmvl53l1_ipp_call(STMVL53L1_IPP_HISTOGRAM, input, ARRAY_SIZE(input),
				    output, ARRAY_SIZE(output));
	if (!status && result->active_results > VL53L1_MAX_RANGE_RESULTS)
		return STMVL53L1_IPP_ERROR;

	return status;
}

VL53L1_Error VL53L1_ipp_hist_ambient_dmax(VL53L1_DEV dev, u16 reflectance,
		VL53L1_dmax_calibration_data_t *dmax, VL53L1_hist_gen3_dmax_config_t *dmax_cfg,
		VL53L1_histogram_bin_data_t *bins, s16 *result)
{
	const struct stmvl53l1_ipp_arg input[] = {
		STMVL53L1_IPP_SCALAR(reflectance), STMVL53L1_IPP_BLOB(dmax),
		STMVL53L1_IPP_BLOB(dmax_cfg), STMVL53L1_IPP_BLOB(bins),
	};
	const struct stmvl53l1_ipp_arg output[] = { STMVL53L1_IPP_BLOB(result) };

	return stmvl53l1_ipp_call(STMVL53L1_IPP_AMBIENT_DMAX, input, ARRAY_SIZE(input),
				 output, ARRAY_SIZE(output));
}

VL53L1_Error VL53L1_ipp_xtalk_calibration_process_data(VL53L1_DEV dev,
		VL53L1_xtalk_range_results_t *ranges, VL53L1_xtalk_histogram_data_t *shape,
		VL53L1_xtalk_calibration_results_t *calibration)
{
	const struct stmvl53l1_ipp_arg input[] = { STMVL53L1_IPP_BLOB(ranges) };
	const struct stmvl53l1_ipp_arg output[] = {
		STMVL53L1_IPP_BLOB(shape), STMVL53L1_IPP_BLOB(calibration),
	};

	return stmvl53l1_ipp_call(STMVL53L1_IPP_XTALK, input, ARRAY_SIZE(input),
				 output, ARRAY_SIZE(output));
}

VL53L1_Error VL53L1_ipp_generate_dual_reflectance_xtalk_samples(VL53L1_DEV dev,
		VL53L1_xtalk_range_results_t *ranges, u16 distance, u8 reflectance,
		VL53L1_histogram_bin_data_t *result)
{
	const struct stmvl53l1_ipp_arg input[] = {
		STMVL53L1_IPP_BLOB(ranges), STMVL53L1_IPP_SCALAR(distance),
		STMVL53L1_IPP_SCALAR(reflectance),
	};
	const struct stmvl53l1_ipp_arg output[] = { STMVL53L1_IPP_BLOB(result) };

	return stmvl53l1_ipp_call(STMVL53L1_IPP_DUAL_REFLECTANCE, input, ARRAY_SIZE(input),
				 output, ARRAY_SIZE(output));
}

int stmvl53l1_ipp_init(void)
{
	struct netlink_kernel_cfg cfg = {
		.input = stmvl53l1_ipp_receive,
	};
	int ret;

	ret = netlink_register_notifier(&stmvl53l1_ipp_notifier);
	if (ret)
		return ret;

	ipp_socket = netlink_kernel_create(&init_net, netlink_protocol_type, &cfg);
	if (ipp_socket)
		return 0;

	netlink_unregister_notifier(&stmvl53l1_ipp_notifier);
	return -EADDRINUSE;
}

void stmvl53l1_ipp_exit(void)
{
	netlink_kernel_release(ipp_socket);
	netlink_unregister_notifier(&stmvl53l1_ipp_notifier);
}
