// SPDX-License-Identifier: GPL-2.0

/* Copyright (c) 2013-2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2018-2024 Linaro Ltd.
 */

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/if.h>
#include <linux/kref.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pstore_ram.h>
#include <linux/qrtr.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include "ipa.h"
#include "ipa_ipacm.h"
#include "ipa_ipacm_rmnet.h"
#include "ipa_mem.h"
#include "ipa_modem.h"
#include "ipa_qmi_msg.h"

/**
 * DOC: AP/Modem QMI Handshake
 *
 * The AP and modem perform a "handshake" at initialization time to ensure
 * both sides know when everything is ready to begin operating.  The AP
 * driver (this code) uses two QMI handles (endpoints) for this; a client
 * using a service on the modem, and server to service modem requests (and
 * to supply an indication message from the AP).  Once the handshake is
 * complete, the AP and modem may begin IPA operation.  This occurs
 * only when the AP IPA driver, modem IPA driver, and IPA microcontroller
 * are ready.
 *
 * The QMI service on the modem expects to receive an INIT_DRIVER request from
 * the AP, which contains parameters used by the modem during initialization.
 * The AP sends this request as soon as it is knows the modem side service
 * is available.  The modem responds to this request, and if this response
 * contains a success result, the AP knows the modem IPA driver is ready.
 *
 * The modem is responsible for loading firmware on the IPA microcontroller.
 * This occurs only during the initial modem boot.  The modem sends a
 * separate DRIVER_INIT_COMPLETE request to the AP to report that the
 * microcontroller is ready.  The AP may assume the microcontroller is
 * ready and remain so (even if the modem reboots) once it has received
 * and responded to this request.
 *
 * There is one final exchange involved in the handshake.  It is required
 * on the initial modem boot, but optional (but in practice does occur) on
 * subsequent boots.  The modem expects to receive a final INIT_COMPLETE
 * indication message from the AP when it is about to begin its normal
 * operation.  The AP will only send this message after it has received
 * and responded to an INDICATION_REGISTER request from the modem.
 *
 * So in summary:
 * - Whenever the AP learns the modem has booted and its IPA QMI service
 *   is available, it sends an INIT_DRIVER request to the modem.  The
 *   modem supplies a success response when it is ready to operate.
 * - On the initial boot, the modem sets up the IPA microcontroller, and
 *   sends a DRIVER_INIT_COMPLETE request to the AP when this is done.
 * - When the modem is ready to receive an INIT_COMPLETE indication from
 *   the AP, it sends an INDICATION_REGISTER request to the AP.
 * - On the initial modem boot, everything is ready when:
 *	- AP has received a success response from its INIT_DRIVER request
 *	- AP has responded to a DRIVER_INIT_COMPLETE request
 *	- AP has responded to an INDICATION_REGISTER request from the modem
 *	- AP has sent an INIT_COMPLETE indication to the modem
 * - On subsequent modem boots, everything is ready when:
 *	- AP has received a success response from its INIT_DRIVER request
 *	- AP has responded to a DRIVER_INIT_COMPLETE request
 * - The INDICATION_REGISTER request and INIT_COMPLETE indication are
 *   optional for non-initial modem boots, and have no bearing on the
 *   determination of when things are "ready"
 */

#define IPA_HOST_SERVICE_SVC_ID		0x31
#define IPA_HOST_SVC_VERS		1
#define IPA_HOST_SERVICE_INS_ID		1

#define IPA_MODEM_SERVICE_SVC_ID	0x31
#define IPA_MODEM_SERVICE_INS_ID	2
#define IPA_MODEM_SVC_VERS		1

#define QMI_INIT_DRIVER_TIMEOUT		60000	/* A minute in milliseconds */

#define IPA_QMI_FILTER_TIMEOUT		5000
#define IPA_WAN_IOC_MAGIC		0x69
#define IPA_WAN_IOC_FILTER_INDEX	1
#define IPA_WAN_IOC_SET_DATA_QUOTA	4
#define IPA_WAN_IOC_SET_TETHER_PIPE	5
#define IPA_WAN_IOC_RESET_TETHER_STATS	7
#define IPA_WAN_IOC_INSTALL_FILTER_EX	9
#define IPA_WAN_IOC_QUERY_TETHER_ALL	10
#define IPA_WAN_IOC_NOTIFY_WAN_STATE	11
#define IPA_WAN_IOC_ADD_OFFLOAD_CONN	18
#define IPA_WAN_IOC_RMV_OFFLOAD_CONN	19

#define IPA_QMI_TETHER_PIPE_MAX		32

/* Fixed wire size of an EX or EX2 match, with all equation slots. */
#define IPA_QMI_FILTER_SPEC_EX_SZ	173

struct ipa_wan_set_data_quota {
	char interface_name[IFNAMSIZ];
	u64 quota_mbytes;
	u8 set_quota;
};

struct ipa_wan_set_tether_client_pipe {
	u32 ipa_client;
	u8 reset_client;
	u32 ul_src_pipe_len;
	u32 ul_src_pipe_list[IPA_QMI_PIPE_MAX];
	u32 dl_dst_pipe_len;
	u32 dl_dst_pipe_list[IPA_QMI_PIPE_MAX];
};

struct ipa_wan_reset_tether_stats {
	char upstream_iface[IFNAMSIZ];
	u8 reset_stats;
};

struct ipa_wan_query_tether_stats_all {
	char upstream_iface[IFNAMSIZ];
	u32 ipa_client;
	u8 reset_stats;
	u64 tx_bytes;
	u64 rx_bytes;
};

struct ipa_wan_notify_wan_state {
	u8 up;
};

static_assert(sizeof(struct ipa_ipacm_ext_prop) == 216);
static_assert(offsetof(struct ipa_ipacm_ext_prop, mux_id) == 196);
static_assert(sizeof(struct ipa_qmi_install_filter_ex_req) == 42296);
static_assert(offsetof(struct ipa_qmi_install_filter_ex_req, rule_ex2) ==
	      28208);
static_assert(sizeof(struct ipa_qmi_filter_installed_req) == 1908);
static_assert(offsetof(struct ipa_qmi_filter_installed_req, rule_id) == 580);
static_assert(sizeof(struct ipa_wan_set_data_quota) == 32);
static_assert(sizeof(struct ipa_wan_set_tether_client_pipe) == 176);
static_assert(sizeof(struct ipa_wan_reset_tether_stats) == 17);
static_assert(sizeof(struct ipa_wan_query_tether_stats_all) == 40);
static_assert(sizeof(struct ipa_wan_notify_wan_state) == 1);
static_assert(sizeof(struct ipa_qmi_add_offload_conn_req) == 14124);
static_assert(sizeof(struct ipa_qmi_rmv_offload_conn_req) == 524);

struct ipa_qmi_tether_pipe {
	u32 client;
	bool valid;
	bool uplink;
};

struct ipa_qmi_offload_entry {
	u32 rule_id;
	u32 handle;
	bool valid;
};

struct ipa_qmi_ipacm {
	struct miscdevice misc;
	struct kref ref;
	struct mutex ioctl_lock;
	spinlock_t cache_lock;
	struct ipa *ipa;
	struct ipa_qmi_tether_pipe tether_pipes[IPA_QMI_TETHER_PIPE_MAX];
	struct ipa_qmi_offload_entry offload_cache[IPA_QMI_FILTER_MAX];
	u32 offload_count;
	bool wan_up;
};

struct ipa_qmi_ipacm_rules {
	struct rcu_head rcu;
	u32 count;
	struct ipa_ipacm_ext_prop rule[];
};

static bool ipa_qmi_get_modem(struct ipa_qmi *qmi, struct sockaddr_qrtr *sq,
			     bool require_ready)
{
	guard(spinlock)(&qmi->modem_lock);
	if (qmi->stopping || !qmi->modem_sq.sq_family ||
	    (require_ready && !READ_ONCE(qmi->modem_ready)))
		return false;
	*sq = qmi->modem_sq;
	return true;
}

static int ipa_qmi_request(struct ipa_qmi *ipa_qmi, struct sockaddr_qrtr *sq,
			   unsigned int msg, size_t len,
			   const struct qmi_elem_info *req_ei, const void *req,
			   const struct qmi_elem_info *rsp_ei, void *rsp)
{
	struct qmi_handle *qmi = &ipa_qmi->client_handle;
	struct qmi_response_type_v01 *status = rsp;
	struct qmi_txn txn;
	int ret;

	status->result = QMI_RESULT_FAILURE_V01;
	status->error = QMI_ERR_MALFORMED_MSG_V01;
	ret = qmi_txn_init(qmi, &txn, rsp_ei, rsp);
	if (ret < 0)
		return ret;

	ret = qmi_send_request(qmi, sq, &txn, msg, len, req_ei, req);
	if (ret) {
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, msecs_to_jiffies(IPA_QMI_FILTER_TIMEOUT));
	if (ret < 0)
		return ret;
	if (status->result != QMI_RESULT_SUCCESS_V01 ||
	    status->error != QMI_ERR_NONE_V01)
		return -EREMOTEIO;

	return 0;
}

static int ipa_qmi_notify_filter(struct ipa_qmi *qmi, struct sockaddr_qrtr *sq,
				 const struct ipa_qmi_filter_installed_req *req)
{
	struct ipa_driver_init_complete_rsp rsp = {};

	return ipa_qmi_request(qmi, sq, IPA_QMI_FILTER_INSTALLED,
			       IPA_QMI_FILTER_INSTALLED_REQ_SZ,
			       ipa_qmi_filter_installed_req_ei, req,
			       ipa_driver_init_complete_rsp_ei, &rsp);
}

static bool ipa_qmi_filter_eq_valid(const struct ipa_ipacm_rule_eq *eq)
{
	return eq->range_count <= ARRAY_SIZE(eq->range) &&
	       eq->mask32_count <= ARRAY_SIZE(eq->mask32) &&
	       eq->ihl_mask32_count <= ARRAY_SIZE(eq->ihl_mask32) &&
	       eq->mask128_count <= ARRAY_SIZE(eq->mask128);
}

static bool ipa_qmi_filter_ex_valid(const struct ipa_qmi_filter_spec_ex *rule,
				  u32 count)
{
	for (u32 i = 0; i < count; i++) {
		const struct ipa_qmi_filter_match *match = &rule[i].match;

		if (match->ip != IPA_QMI_FILTER_IPV4 &&
		    match->ip != IPA_QMI_FILTER_IPV6)
			return false;
		if (match->action < IPA_QMI_FILTER_SRC_NAT ||
		    match->action > IPA_QMI_FILTER_EXCEPTION ||
		    match->route_index_valid != 1 || match->mux_id_valid != 1 ||
		    match->mux_id > U8_MAX || rule[i].hashable > 1 ||
		    !ipa_qmi_filter_eq_valid(&match->eq))
			return false;
	}

	return true;
}

static int
ipa_qmi_install_filter_ex(struct ipa *ipa, struct sockaddr_qrtr *sq,
			  const struct ipa_qmi_install_filter_ex_req *req)
{
	struct ipa_qmi_install_filter_ex_rsp rsp = {};
	size_t len = 0;

	if (req->source_pipe_valid ||
	    req->rule_ex_count > ARRAY_SIZE(req->rule_ex) ||
	    req->rule_ex2_count > ARRAY_SIZE(req->rule_ex2) ||
	    req->xlat_count > ARRAY_SIZE(req->xlat) ||
	    req->firewall_count > ARRAY_SIZE(req->firewall))
		return -EINVAL;

	if (req->rule_ex_valid) {
		if (!ipa_qmi_filter_ex_valid(req->rule_ex, req->rule_ex_count))
			return -EINVAL;
		len += 4 + IPA_QMI_FILTER_SPEC_EX_SZ * req->rule_ex_count;
	}
	if (req->rule_ex2_valid) {
		if (!ipa_qmi_filter_ex_valid(req->rule_ex2, req->rule_ex2_count))
			return -EINVAL;
		len += 4 + IPA_QMI_FILTER_SPEC_EX_SZ * req->rule_ex2_count;
	}
	if (req->ipv4_count_valid)
		len += 7;
	if (req->ipv6_count_valid)
		len += 7;
	if (req->xlat_valid)
		len += 4 + sizeof(req->xlat[0]) * req->xlat_count;
	if (req->firewall_valid)
		len += 4 + sizeof(req->firewall[0]) * req->firewall_count;

	return ipa_qmi_request(&ipa->qmi, sq, IPA_QMI_INSTALL_FILTER_RULE_EX, len,
			       ipa_qmi_install_filter_ex_req_ei,
			       len ? req : NULL,
			       ipa_qmi_install_filter_ex_rsp_ei, &rsp);
}

static int ipa_qmi_ipacm_notify(struct ipa *ipa, struct sockaddr_qrtr *sq,
			       const struct ipa_qmi_filter_installed_req *req)
{
	if (req->status != QMI_RESULT_SUCCESS_V01 ||
	    (req->rule_id_valid != 1 && req->rule_id_ex_valid != 1) ||
	    req->rule_id_count > ARRAY_SIZE(req->rule_id) ||
	    req->rule_id_ex_count > ARRAY_SIZE(req->rule_id_ex) ||
	    req->filter_index_count > ARRAY_SIZE(req->filter_index) ||
	    req->dst_pipe_count > ARRAY_SIZE(req->dst_pipe) ||
	    req->source_pipe >= ipa->endpoint_count ||
	    req->embedded_mux_valid != req->embedded_pipe_valid ||
	    req->embedded_pipe_valid > 1 ||
	    (req->embedded_pipe_valid &&
	     req->embedded_pipe >= ipa->endpoint_count))
		return -EINVAL;

	return ipa_qmi_notify_filter(&ipa->qmi, sq, req);
}

static bool ipa_qmi_offload_ex2_valid(const struct ipa_qmi_filter_spec_ex *rule,
				      u32 count)
{
	for (u32 i = 0; i < count; i++) {
		const struct ipa_qmi_filter_match *match = &rule[i].match;

		if (match->ip != IPA_QMI_FILTER_IPV4 &&
		    match->ip != IPA_QMI_FILTER_IPV6)
			return false;
		if (match->action < IPA_QMI_FILTER_SRC_NAT ||
		    match->action > IPA_QMI_FILTER_EXCEPTION ||
		    match->route_index_valid > 1 || match->mux_id_valid != 1 ||
		    match->mux_id > U8_MAX || rule[i].hashable > 1 ||
		    !ipa_qmi_filter_eq_valid(&match->eq))
			return false;
	}

	return true;
}

static int ipa_qmi_ipacm_set_data_quota(struct ipa *ipa,
					struct sockaddr_qrtr *sq,
					struct ipa_wan_set_data_quota *data)
{
	struct ipa_driver_init_complete_rsp rsp = {};
	struct ipa_qmi_set_data_quota_req qmi_req = {};
	u8 mux_id;

	data->interface_name[IFNAMSIZ - 1] = '\0';
	if (!ipa_ipacm_rmnet_mux(ipa, data->interface_name, &mux_id)) {
		if (!str_has_prefix(data->interface_name, "rmnet"))
			return 0;
		return -ENODEV;
	}

	if (!data->set_quota)
		return ipa_qmi_request(&ipa->qmi, sq,
				       IPA_QMI_STOP_DATA_USAGE_QUOTA,
				       IPA_QMI_STOP_DATA_USAGE_QUOTA_REQ_SZ,
				       ipa_qmi_stop_data_quota_req_ei, NULL,
				       ipa_driver_init_complete_rsp_ei, &rsp);

	qmi_req.apn_quota_valid = 1;
	qmi_req.apn_quota_count = 1;
	qmi_req.apn_quota[0].mux_id = mux_id;
	qmi_req.apn_quota[0].num_mbytes = data->quota_mbytes;

	return ipa_qmi_request(&ipa->qmi, sq, IPA_QMI_SET_DATA_USAGE_QUOTA,
			       IPA_QMI_SET_DATA_USAGE_QUOTA_REQ_SZ,
			       ipa_qmi_set_data_quota_req_ei, &qmi_req,
			       ipa_driver_init_complete_rsp_ei, &rsp);
}

static int
ipa_qmi_ipacm_set_tether_pipe(struct ipa_qmi_ipacm *ctx, struct ipa *ipa,
			      const struct ipa_wan_set_tether_client_pipe *data)
{
	u32 pipe;

	if (data->ul_src_pipe_len > ARRAY_SIZE(data->ul_src_pipe_list) ||
	    data->dl_dst_pipe_len > ARRAY_SIZE(data->dl_dst_pipe_list))
		return -EINVAL;

	for (u32 i = 0; i < data->ul_src_pipe_len; i++) {
		pipe = data->ul_src_pipe_list[i];
		if (pipe >= ARRAY_SIZE(ctx->tether_pipes) ||
		    pipe >= ipa->endpoint_count)
			continue;
		if (data->reset_client) {
			ctx->tether_pipes[pipe] = (struct ipa_qmi_tether_pipe){};
		} else {
			ctx->tether_pipes[pipe].client = data->ipa_client;
			ctx->tether_pipes[pipe].valid = true;
			ctx->tether_pipes[pipe].uplink = true;
		}
	}

	for (u32 i = 0; i < data->dl_dst_pipe_len; i++) {
		pipe = data->dl_dst_pipe_list[i];
		if (pipe >= ARRAY_SIZE(ctx->tether_pipes) ||
		    pipe >= ipa->endpoint_count)
			continue;
		if (data->reset_client) {
			ctx->tether_pipes[pipe] = (struct ipa_qmi_tether_pipe){};
		} else {
			ctx->tether_pipes[pipe].client = data->ipa_client;
			ctx->tether_pipes[pipe].valid = true;
			ctx->tether_pipes[pipe].uplink = false;
		}
	}

	return 0;
}

static int ipa_qmi_get_pipe_stats(struct ipa *ipa, struct sockaddr_qrtr *sq,
				  bool reset,
				  struct ipa_qmi_get_data_stats_rsp *rsp)
{
	struct ipa_qmi_get_data_stats_req qmi_req = {
		.ipa_stats_type = IPA_QMI_STATS_TYPE_PIPE,
		.reset_stats_valid = reset ? 1 : 0,
		.reset_stats = reset ? 1 : 0,
	};

	return ipa_qmi_request(&ipa->qmi, sq, IPA_QMI_GET_DATA_STATS,
			       IPA_QMI_GET_DATA_STATS_REQ_SZ,
			       ipa_qmi_get_data_stats_req_ei, &qmi_req,
			       ipa_qmi_get_data_stats_rsp_ei, rsp);
}

static int
ipa_qmi_ipacm_reset_tether_stats(struct ipa *ipa, struct sockaddr_qrtr *sq,
				 struct ipa_wan_reset_tether_stats *data)
{
	struct ipa_qmi_get_data_stats_rsp *rsp __free(kfree) = NULL;
	u8 mux_id;

	data->upstream_iface[IFNAMSIZ - 1] = '\0';
	if (data->upstream_iface[0] &&
	    !ipa_ipacm_rmnet_mux(ipa, data->upstream_iface, &mux_id))
		return 0;

	rsp = kzalloc_obj(*rsp);
	if (!rsp)
		return -ENOMEM;

	return ipa_qmi_get_pipe_stats(ipa, sq, true, rsp);
}

static int
ipa_qmi_ipacm_query_tether_all(struct ipa_qmi_ipacm *ctx, struct ipa *ipa,
			       struct sockaddr_qrtr *sq,
			       struct ipa_wan_query_tether_stats_all *data)
{
	struct ipa_qmi_get_data_stats_rsp *rsp __free(kfree) = NULL;
	u32 count;
	u8 mux_id;
	int ret;

	data->tx_bytes = 0;
	data->rx_bytes = 0;
	data->upstream_iface[IFNAMSIZ - 1] = '\0';
	if (!ipa_ipacm_rmnet_mux(ipa, data->upstream_iface, &mux_id))
		return 0;

	rsp = kzalloc_obj(*rsp);
	if (!rsp)
		return -ENOMEM;

	ret = ipa_qmi_get_pipe_stats(ipa, sq, !!data->reset_stats, rsp);
	if (ret)
		return ret;

	if (rsp->ul_src_pipe_stats_valid) {
		count = min_t(u32, rsp->ul_src_pipe_stats_count,
			      ARRAY_SIZE(rsp->ul_src_pipe_stats));
		for (u32 i = 0; i < count; i++) {
			const struct ipa_qmi_pipe_stats *st =
				&rsp->ul_src_pipe_stats[i];

			if (st->pipe_index < ARRAY_SIZE(ctx->tether_pipes) &&
			    ctx->tether_pipes[st->pipe_index].valid &&
			    ctx->tether_pipes[st->pipe_index].uplink &&
			    ctx->tether_pipes[st->pipe_index].client ==
			    data->ipa_client)
				data->tx_bytes += st->num_ipv4_bytes +
						  st->num_ipv6_bytes;
		}
	}

	if (rsp->dl_dst_pipe_stats_valid) {
		count = min_t(u32, rsp->dl_dst_pipe_stats_count,
			      ARRAY_SIZE(rsp->dl_dst_pipe_stats));
		for (u32 i = 0; i < count; i++) {
			const struct ipa_qmi_pipe_stats *st =
				&rsp->dl_dst_pipe_stats[i];

			if (st->pipe_index < ARRAY_SIZE(ctx->tether_pipes) &&
			    ctx->tether_pipes[st->pipe_index].valid &&
			    !ctx->tether_pipes[st->pipe_index].uplink &&
			    ctx->tether_pipes[st->pipe_index].client ==
			    data->ipa_client)
				data->rx_bytes += st->num_ipv4_bytes +
						  st->num_ipv6_bytes;
		}
	}

	return 0;
}

static void ipa_qmi_clear_offload_cache(struct ipa_qmi_ipacm *ctx)
{
	guard(spinlock)(&ctx->cache_lock);
	memset(ctx->offload_cache, 0, sizeof(ctx->offload_cache));
	ctx->offload_count = 0;
}

static int
ipa_qmi_ipacm_add_offload(struct ipa_qmi_ipacm *ctx, struct ipa *ipa,
			  struct sockaddr_qrtr *sq,
			  const struct ipa_qmi_add_offload_conn_req *req)
{
	struct ipa_qmi_add_offload_conn_rsp *rsp __free(kfree) = NULL;
	u32 rule_count = req->rule_ex2_valid ? req->rule_ex2_count : 0;
	size_t len = 0;
	int ret;

	if (req->rule_ex2_count > ARRAY_SIZE(req->rule_ex2) ||
	    req->xlat_count > ARRAY_SIZE(req->xlat))
		return -EINVAL;

	scoped_guard(spinlock, &ctx->cache_lock) {
		if (rule_count > IPA_QMI_FILTER_MAX - ctx->offload_count)
			return -EINVAL;
	}

	if (req->rule_ex2_valid) {
		if (!ipa_qmi_offload_ex2_valid(req->rule_ex2,
					       req->rule_ex2_count))
			return -EINVAL;
		len += 4 + IPA_QMI_FILTER_SPEC_EX_SZ * req->rule_ex2_count;
	}
	if (req->ipv4_count_valid)
		len += 7;
	if (req->ipv6_count_valid)
		len += 7;
	if (req->xlat_valid)
		len += 4 + sizeof(req->xlat[0]) * req->xlat_count;
	if (req->embedded_mux_valid)
		len += 7;
	if (req->default_mhi_path_valid)
		len += 4;

	rsp = kzalloc_obj(*rsp);
	if (!rsp)
		return -ENOMEM;

	ret = ipa_qmi_request(&ipa->qmi, sq, IPA_QMI_ADD_OFFLOAD_CONNECTION,
			      len, ipa_qmi_add_offload_conn_req_ei,
			      len ? req : NULL,
			      ipa_qmi_add_offload_conn_rsp_ei, rsp);
	if (ret)
		return ret;

	if (!rule_count)
		return 0;

	if (!rsp->mapping_valid || rsp->mapping_count != rule_count)
		return -ERANGE;

	for (u32 i = 0; i < rule_count; i++) {
		if (rsp->mapping[i].identifier != req->rule_ex2[i].rule_id)
			return -EINVAL;
	}

	guard(spinlock)(&ctx->cache_lock);
	if (rule_count > IPA_QMI_FILTER_MAX - ctx->offload_count)
		return -EINVAL;
	for (u32 i = 0; i < rule_count; i++) {
		u32 slot;

		for (slot = 0; slot < ARRAY_SIZE(ctx->offload_cache); slot++) {
			if (!ctx->offload_cache[slot].valid)
				break;
		}
		if (slot == ARRAY_SIZE(ctx->offload_cache))
			return -EINVAL;

		ctx->offload_cache[slot].rule_id = rsp->mapping[i].identifier;
		ctx->offload_cache[slot].handle = rsp->mapping[i].handle;
		ctx->offload_cache[slot].valid = true;
		ctx->offload_count++;
	}

	return 0;
}

static int
ipa_qmi_ipacm_rmv_offload(struct ipa_qmi_ipacm *ctx, struct ipa *ipa,
			  struct sockaddr_qrtr *sq,
			  struct ipa_qmi_rmv_offload_conn_req *req)
{
	struct ipa_driver_init_complete_rsp rsp = {};
	u32 slots[IPA_QMI_FILTER_MAX];
	u32 count = req->mapping_valid ? req->mapping_count : 0;
	size_t len = 0;

	if ((!req->clean_all_valid && !count) ||
	    req->mapping_count > ARRAY_SIZE(req->mapping))
		return -EINVAL;

	scoped_guard(spinlock, &ctx->cache_lock) {
		if (count > ctx->offload_count)
			return -EINVAL;

		for (u32 i = 0; i < count; i++) {
			u32 id = req->mapping[i].identifier;
			u32 slot;

			for (slot = 0; slot < ARRAY_SIZE(ctx->offload_cache);
			     slot++) {
				if (ctx->offload_cache[slot].valid &&
				    ctx->offload_cache[slot].rule_id == id)
					break;
			}
			if (slot == ARRAY_SIZE(ctx->offload_cache))
				return -EINVAL;
			slots[i] = slot;
		}

		for (u32 i = 0; i < count; i++) {
			u32 slot = slots[i];

			req->mapping[i].handle = ctx->offload_cache[slot].handle;
			ctx->offload_cache[slot].valid = false;
			ctx->offload_count--;
		}

		if (req->clean_all_valid && req->clean_all) {
			memset(ctx->offload_cache, 0,
			       sizeof(ctx->offload_cache));
			ctx->offload_count = 0;
		}
	}

	if (req->mapping_valid)
		len += 4 + sizeof(req->mapping[0]) * req->mapping_count;
	if (req->clean_all_valid)
		len += 4;

	return ipa_qmi_request(&ipa->qmi, sq, IPA_QMI_RMV_OFFLOAD_CONNECTION,
			       len, ipa_qmi_rmv_offload_conn_req_ei,
			       len ? req : NULL,
			       ipa_driver_init_complete_rsp_ei, &rsp);
}

static void ipa_qmi_ipacm_free(struct kref *ref)
{
	struct ipa_qmi_ipacm *ctx = container_of(ref, struct ipa_qmi_ipacm, ref);

	put_device(ctx->misc.parent);
	kfree(ctx);
}

static int ipa_qmi_ipacm_open(struct inode *inode, struct file *file)
{
	struct ipa_qmi_ipacm *ctx = container_of(file->private_data,
						struct ipa_qmi_ipacm, misc);

	if (!READ_ONCE(ctx->ipa))
		return -ENODEV;
	kref_get(&ctx->ref);
	file->private_data = ctx;

	return nonseekable_open(inode, file);
}

static int ipa_qmi_ipacm_release(struct inode *inode, struct file *file)
{
	struct ipa_qmi_ipacm *ctx = file->private_data;

	kref_put(&ctx->ref, ipa_qmi_ipacm_free);
	return 0;
}

static long ipa_qmi_ipacm_ioctl_arg(struct file *file, unsigned int cmd,
				   void __user *arg, size_t ptr_size)
{
	struct ipa_qmi_ipacm *ctx = file->private_data;
	struct sockaddr_qrtr sq;
	struct ipa *ipa;
	bool need_modem = true;
	bool copy_back = true;
	unsigned int nr;
	void *req;
	size_t size;
	int ret;

	if (_IOC_DIR(cmd) != (_IOC_READ | _IOC_WRITE) ||
	    _IOC_TYPE(cmd) != IPA_WAN_IOC_MAGIC ||
	    _IOC_SIZE(cmd) != ptr_size)
		return -ENOTTY;

	nr = _IOC_NR(cmd);
	switch (nr) {
	case IPA_WAN_IOC_FILTER_INDEX:
		size = sizeof(struct ipa_qmi_filter_installed_req);
		break;
	case IPA_WAN_IOC_SET_DATA_QUOTA:
		size = sizeof(struct ipa_wan_set_data_quota);
		break;
	case IPA_WAN_IOC_SET_TETHER_PIPE:
		size = sizeof(struct ipa_wan_set_tether_client_pipe);
		need_modem = false;
		copy_back = false;
		break;
	case IPA_WAN_IOC_RESET_TETHER_STATS:
		size = sizeof(struct ipa_wan_reset_tether_stats);
		copy_back = false;
		break;
	case IPA_WAN_IOC_INSTALL_FILTER_EX:
		size = sizeof(struct ipa_qmi_install_filter_ex_req);
		break;
	case IPA_WAN_IOC_QUERY_TETHER_ALL:
		size = sizeof(struct ipa_wan_query_tether_stats_all);
		break;
	case IPA_WAN_IOC_NOTIFY_WAN_STATE:
		size = sizeof(struct ipa_wan_notify_wan_state);
		need_modem = false;
		copy_back = false;
		break;
	case IPA_WAN_IOC_ADD_OFFLOAD_CONN:
		size = sizeof(struct ipa_qmi_add_offload_conn_req);
		break;
	case IPA_WAN_IOC_RMV_OFFLOAD_CONN:
		size = sizeof(struct ipa_qmi_rmv_offload_conn_req);
		break;
	default:
		return -ENOTTY;
	}

	req = vmemdup_user(arg, size);
	if (IS_ERR(req))
		return PTR_ERR(req);

	scoped_guard(mutex, &ctx->ioctl_lock) {
		ipa = ctx->ipa;
		if (!ipa) {
			ret = -ENODEV;
		} else if (need_modem &&
			   !ipa_qmi_get_modem(&ipa->qmi, &sq, true)) {
			ret = -EAGAIN;
		} else {
			switch (nr) {
			case IPA_WAN_IOC_FILTER_INDEX:
				ret = ipa_qmi_ipacm_notify(ipa, &sq, req);
				break;
			case IPA_WAN_IOC_SET_DATA_QUOTA:
				ret = ipa_qmi_ipacm_set_data_quota(ipa, &sq,
								   req);
				break;
			case IPA_WAN_IOC_SET_TETHER_PIPE:
				ret = ipa_qmi_ipacm_set_tether_pipe(ctx, ipa,
								    req);
				break;
			case IPA_WAN_IOC_RESET_TETHER_STATS:
				ret = ipa_qmi_ipacm_reset_tether_stats(ipa, &sq,
								       req);
				break;
			case IPA_WAN_IOC_INSTALL_FILTER_EX:
				ret = ipa_qmi_install_filter_ex(ipa, &sq, req);
				break;
			case IPA_WAN_IOC_QUERY_TETHER_ALL:
				ret = ipa_qmi_ipacm_query_tether_all(ctx, ipa,
								     &sq, req);
				break;
			case IPA_WAN_IOC_NOTIFY_WAN_STATE:
				ctx->wan_up =
					!!((const struct ipa_wan_notify_wan_state *)req)->up;
				ret = 0;
				break;
			case IPA_WAN_IOC_ADD_OFFLOAD_CONN:
				ret = ipa_qmi_ipacm_add_offload(ctx, ipa, &sq,
								req);
				break;
			case IPA_WAN_IOC_RMV_OFFLOAD_CONN:
				ret = ipa_qmi_ipacm_rmv_offload(ctx, ipa, &sq,
								req);
				break;
			default:
				ret = -ENOTTY;
				break;
			}
		}
	}
	if (!ret && copy_back && copy_to_user(arg, req, size))
		ret = -EFAULT;
	kvfree(req);

	return ret;
}

static long ipa_qmi_ipacm_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	return ipa_qmi_ipacm_ioctl_arg(file, cmd, (void __user *)arg,
				      sizeof(void *));
}

#ifdef CONFIG_COMPAT
static long ipa_qmi_ipacm_compat_ioctl(struct file *file, unsigned int cmd,
				      unsigned long arg)
{
	return ipa_qmi_ipacm_ioctl_arg(file, cmd, compat_ptr(arg),
				      sizeof(compat_uptr_t));
}
#endif

static const struct file_operations ipa_qmi_ipacm_fops = {
	.owner = THIS_MODULE,
	.open = ipa_qmi_ipacm_open,
	.release = ipa_qmi_ipacm_release,
	.unlocked_ioctl = ipa_qmi_ipacm_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ipa_qmi_ipacm_compat_ioctl,
#endif
};

static int ipa_qmi_ipacm_start(struct ipa *ipa)
{
	struct ipa_qmi_ipacm *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	kref_init(&ctx->ref);
	mutex_init(&ctx->ioctl_lock);
	spin_lock_init(&ctx->cache_lock);
	ctx->ipa = ipa;
	ctx->misc.minor = MISC_DYNAMIC_MINOR;
	ctx->misc.name = "wwan_ioctl";
	ctx->misc.fops = &ipa_qmi_ipacm_fops;
	ctx->misc.parent = get_device(ipa->dev);
	ctx->misc.mode = 0660;
	ret = misc_register(&ctx->misc);
	if (ret) {
		kref_put(&ctx->ref, ipa_qmi_ipacm_free);
		return ret;
	}

	WRITE_ONCE(ipa->qmi.ipacm, ctx);
	return 0;
}

void ipa_qmi_ipacm_stop(struct ipa *ipa)
{
	struct ipa_qmi_ipacm *ctx = READ_ONCE(ipa->qmi.ipacm);

	if (!ctx)
		return;

	scoped_guard(mutex, &ctx->ioctl_lock) {
		if (!ctx->ipa)
			return;
		WRITE_ONCE(ctx->ipa, NULL);
	}
	misc_deregister(&ctx->misc);
}

/* Replacements are serialized by the native IPA server workqueue. */
static void ipa_qmi_publish_rules(struct ipa_qmi *qmi,
				  struct ipa_qmi_ipacm_rules *rules)
{
	struct ipa_qmi_ipacm_rules *old;

	old = rcu_replace_pointer(qmi->rules, rules, true);
	if (old)
		kvfree_rcu(old, rcu);
}

u32 ipa_qmi_ipacm_ext_count(struct ipa *ipa)
{
	const struct ipa_qmi_ipacm_rules *rules;

	guard(rcu)();
	rules = rcu_dereference(ipa->qmi.rules);

	return rules ? rules->count : 0;
}

int ipa_qmi_ipacm_query_ext(struct ipa *ipa, void __user *arg, u8 mux_id)
{
	struct ipa_ipacm_query_props __user *query = arg;
	struct ipa_ipacm_ext_prop *props;
	const struct ipa_qmi_ipacm_rules *rules;
	u32 count;
	int ret = 0;

	if (get_user(count, &query->count))
		return -EFAULT;
	if (count > IPA_QMI_FILTER_MAX)
		return -EINVAL;

	props = kcalloc(count, sizeof(*props), GFP_KERNEL);
	if (!props)
		return -ENOMEM;

	scoped_guard(rcu) {
		rules = rcu_dereference(ipa->qmi.rules);
		if (count != (rules ? rules->count : 0))
			ret = -EINVAL;
		else if (count)
			memcpy(props, rules->rule, count * sizeof(*props));
	}

	if (!ret && count) {
		for (u32 i = 0; i < count; i++)
			props[i].mux_id = mux_id;
		if (copy_to_user(query + 1, props, count * sizeof(*props)))
			ret = -EFAULT;
	}
	kfree(props);

	return ret;
}

enum ipa_wdi2_force_clear_msg {
	IPA_WDI2_FORCE_CLEAR_ENABLE	= 0x25,
	IPA_WDI2_FORCE_CLEAR_DISABLE	= 0x26,
};

struct ipa_wdi2_force_clear_req {
	u32 pipe_mask;
	u32 request_id;
};

static const struct qmi_elem_info ipa_wdi2_force_clear_enable_ei[] = {
	{
		.data_type = QMI_UNSIGNED_4_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.tlv_type = 0x01,
		.offset = offsetof(struct ipa_wdi2_force_clear_req, pipe_mask),
	},
	{
		.data_type = QMI_UNSIGNED_4_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.tlv_type = 0x02,
		.offset = offsetof(struct ipa_wdi2_force_clear_req, request_id),
	},
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_wdi2_force_clear_disable_ei[] = {
	{
		.data_type = QMI_UNSIGNED_4_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.tlv_type = 0x01,
		.offset = offsetof(struct ipa_wdi2_force_clear_req, request_id),
	},
	{ .data_type = QMI_EOTI },
};

int ipa_qmi_wdi2_force_clear(struct ipa *ipa, u32 endpoint, bool enable)
{
	struct ipa_driver_init_complete_rsp rsp = {};
	struct ipa_wdi2_force_clear_req req = {
		.pipe_mask = BIT(endpoint),
		.request_id = endpoint,
	};
	struct sockaddr_qrtr address;

	if (!ipa_qmi_get_modem(&ipa->qmi, &address, true))
		return -ENOTCONN;

	return ipa_qmi_request(&ipa->qmi, &address,
			       enable ? IPA_WDI2_FORCE_CLEAR_ENABLE :
					IPA_WDI2_FORCE_CLEAR_DISABLE,
			       enable ? 14 : 7,
			       enable ? ipa_wdi2_force_clear_enable_ei :
					ipa_wdi2_force_clear_disable_ei,
			       &req, ipa_driver_init_complete_rsp_ei, &rsp);
}

/* Send an INIT_COMPLETE indication message to the modem */
static void ipa_server_init_complete(struct ipa_qmi *ipa_qmi)
{
	struct ipa *ipa = container_of(ipa_qmi, struct ipa, qmi);
	struct qmi_handle *qmi = &ipa_qmi->server_handle;
	struct ipa_init_complete_ind ind = { };
	struct sockaddr_qrtr sq;
	int ret;

	lockdep_assert_held(&ipa_qmi->indication_lock);
	if (!ipa_qmi_get_modem(ipa_qmi, &sq, true) ||
	    ipa_qmi->indication_sq.sq_node != sq.sq_node)
		return;

	/* The modem QMI server and subscriber can use different ports. */
	sq.sq_port = ipa_qmi->indication_sq.sq_port;
	ind.status.result = QMI_RESULT_SUCCESS_V01;
	ind.status.error = QMI_ERR_NONE_V01;

	ret = qmi_send_indication(qmi, &sq, IPA_QMI_INIT_COMPLETE,
				   IPA_QMI_INIT_COMPLETE_IND_SZ,
				   ipa_init_complete_ind_ei, &ind);
	if (ret) {
		dev_err(ipa->dev,
			"error %d sending init complete indication\n", ret);
	} else {
		ipa_qmi->indication_sent = true;
		dev_notice_once(ipa->dev, "INIT_COMPLETE sent to modem client %u:%u\n",
				sq.sq_node, sq.sq_port);
	}
}

/* Determine whether everything is ready to start normal operation.
 * We know everything (else) is ready when we know the IPA driver on
 * the modem is ready, and the microcontroller is ready.
 *
 * When the modem boots (or reboots), the handshake sequence starts
 * with the AP sending the modem an INIT_DRIVER request.  Within
 * that request, the uc_loaded flag will be zero (false) for an
 * initial boot, non-zero (true) for a subsequent (SSR) boot.
 */
static void ipa_qmi_ready(struct ipa_qmi *ipa_qmi)
{
	struct ipa *ipa;
	int ret;

	/* The modem client and server callbacks run on separate workers. */
	scoped_guard(mutex, &ipa_qmi->indication_lock) {
		if (!READ_ONCE(ipa_qmi->modem_ready))
			return;

		/* OnePlus sends INIT_COMPLETE independently of the uC response. */
		if (!ipa_qmi->uc_ready && !oneplus_sm8150_machine())
			return;
		if (ipa_qmi->indication_sq.sq_family && !ipa_qmi->indication_sent)
			ipa_server_init_complete(ipa_qmi);

		/* Keep the data path down until the full handshake completes. */
		if (!ipa_qmi->uc_ready ||
		    (ipa_qmi->initial_boot && !ipa_qmi->indication_sent))
			return;
		ipa_qmi->initial_boot = false;
	}

	/* We're ready.  Start up normal operation */
	ipa = container_of(ipa_qmi, struct ipa, qmi);
	if (oneplus_sm8150_machine())
		ramoops_boot_progress("IPA modem handshake complete\n");
	ret = ipa_modem_start(ipa);
	if (oneplus_sm8150_machine())
		ramoops_boot_progress("IPA modem start=%d uc=%d fault=%d\n", ret,
				      READ_ONCE(ipa->uc_loaded), READ_ONCE(ipa->uc_faulted));
	if (ret)
		dev_err(ipa->dev, "error %d starting modem\n", ret);
}

/* All QMI clients from the modem node are gone (modem shut down or crashed). */
static void ipa_server_bye(struct qmi_handle *qmi, unsigned int node)
{
	struct ipa_qmi *ipa_qmi;
	struct ipa *ipa;
	int ret;

	ipa_qmi = container_of(qmi, struct ipa_qmi, server_handle);
	ipa = container_of(ipa_qmi, struct ipa, qmi);

	/* A client may register before its modem service is discovered. */
	scoped_guard(mutex, &ipa_qmi->indication_lock) {
		if (ipa_qmi->indication_sq.sq_node == node) {
			ipa_qmi->indication_sq = (struct sockaddr_qrtr){};
			ipa_qmi->indication_sent = false;
		}

		guard(spinlock)(&ipa_qmi->modem_lock);
		if (!ipa_qmi->modem_sq.sq_family ||
		    ipa_qmi->modem_sq.sq_node != node)
			return;

		memset(&ipa_qmi->modem_sq, 0, sizeof(ipa_qmi->modem_sq));
		WRITE_ONCE(ipa_qmi->modem_ready, false);
	}

	{
		struct ipa_qmi_ipacm *ctx = READ_ONCE(ipa_qmi->ipacm);

		if (ctx)
			ipa_qmi_clear_offload_cache(ctx);
	}
	if (rcu_access_pointer(ipa_qmi->rules)) {
		ret = ipa_ipacm_install_modem_rules(ipa, NULL, 0);
		if (ret)
			dev_warn(ipa->dev, "clearing modem IPA filters: %pe\n",
				 ERR_PTR(ret));
		ipa_qmi_publish_rules(ipa_qmi, NULL);
	}
}

static const struct qmi_ops ipa_server_ops = {
	.bye		= ipa_server_bye,
};

/* Callback function to handle an INDICATION_REGISTER request message from the
 * modem.  This informs the AP that the modem is now ready to receive the
 * INIT_COMPLETE indication message.
 */
static void ipa_server_indication_register(struct qmi_handle *qmi,
					   struct sockaddr_qrtr *sq,
					   struct qmi_txn *txn,
					   const void *decoded)
{
	struct ipa_indication_register_rsp rsp = { };
	struct sockaddr_qrtr modem;
	struct ipa_qmi *ipa_qmi;
	struct ipa *ipa;
	int ret;

	ipa_qmi = container_of(qmi, struct ipa_qmi, server_handle);
	ipa = container_of(ipa_qmi, struct ipa, qmi);

	if (sq->sq_node == qmi->sq.sq_node ||
	    (ipa_qmi_get_modem(ipa_qmi, &modem, false) && sq->sq_node != modem.sq_node))
		return;

	rsp.rsp.result = QMI_RESULT_SUCCESS_V01;
	rsp.rsp.error = QMI_ERR_NONE_V01;

	ret = qmi_send_response(qmi, sq, txn, IPA_QMI_INDICATION_REGISTER,
				IPA_QMI_INDICATION_REGISTER_RSP_SZ,
				ipa_indication_register_rsp_ei, &rsp);
	if (!ret) {
		scoped_guard(mutex, &ipa_qmi->indication_lock) {
			if (ipa_qmi->indication_sq.sq_port != sq->sq_port)
				ipa_qmi->indication_sent = false;
			ipa_qmi->indication_sq = *sq;
		}
		ipa_qmi_ready(ipa_qmi);		/* We might be ready now */
	} else {
		dev_err(ipa->dev,
			"error %d sending register indication response\n", ret);
	}
}

/* Respond to a DRIVER_INIT_COMPLETE request message from the modem. */
static void ipa_server_driver_init_complete(struct qmi_handle *qmi,
					    struct sockaddr_qrtr *sq,
					    struct qmi_txn *txn,
					    const void *decoded)
{
	struct ipa_driver_init_complete_rsp rsp = { };
	struct ipa_qmi *ipa_qmi;
	struct ipa *ipa;
	int ret;

	ipa_qmi = container_of(qmi, struct ipa_qmi, server_handle);
	ipa = container_of(ipa_qmi, struct ipa, qmi);

	rsp.rsp.result = QMI_RESULT_SUCCESS_V01;
	rsp.rsp.error = QMI_ERR_NONE_V01;

	ret = qmi_send_response(qmi, sq, txn, IPA_QMI_DRIVER_INIT_COMPLETE,
				IPA_QMI_DRIVER_INIT_COMPLETE_RSP_SZ,
				ipa_driver_init_complete_rsp_ei, &rsp);
	if (!ret) {
		scoped_guard(mutex, &ipa_qmi->indication_lock)
			ipa_qmi->uc_ready = true;
		ipa_qmi_ready(ipa_qmi);		/* We might be ready now */
	} else {
		dev_err(ipa->dev,
			"error %d sending init complete response\n", ret);
	}
}

static int
ipa_qmi_store_modem_rules(struct ipa *ipa,
			 const struct ipa_qmi_install_filter_req *req,
			 struct ipa_qmi_filter_installed_req *notify)
{
	const struct ipa_endpoint *tx = ipa->name_map[IPA_ENDPOINT_AP_MODEM_TX];
	const struct ipa_qmi_filter_spec_ex *spec;
	struct ipa_qmi_ipacm_rules *rules;
	u32 count;
	int ret;

	if (req->rule_ex_valid == req->rule_ex2_valid ||
	    (req->source_pipe_valid && req->source_pipe != tx->endpoint_id))
		return -EINVAL;

	if (req->rule_ex_valid) {
		count = req->rule_ex_count;
		spec = req->rule_ex;
	} else {
		count = req->rule_ex2_count;
		spec = req->rule_ex2;
	}
	if (count > IPA_QMI_FILTER_MAX ||
	    req->xlat_count > count || req->firewall_count > count)
		return -EINVAL;

	rules = kvzalloc(struct_size(rules, rule, count), GFP_KERNEL);
	if (!rules)
		return -ENOMEM;
	rules->count = count;

	notify->source_pipe = tx->endpoint_id;
	notify->status = QMI_RESULT_SUCCESS_V01;
	notify->rule_id_valid = 1;
	notify->rule_id_count = count;

	for (u32 i = 0; i < count; i++) {
		const struct ipa_qmi_filter_match *match = &spec[i].match;
		struct ipa_ipacm_ext_prop *prop = &rules->rule[i];

		/* The modem's AP uplink rules use IPA table ordinals. */
		if (match->ip < IPA_IPACM_IPV4 ||
		    match->ip >= IPA_IPACM_FAMILY_COUNT ||
		    match->action < 0 ||
		    match->action >= IPA_QMI_FILTER_EXCEPTION ||
		    match->route_index_valid > 1 || match->mux_id_valid > 1 ||
		    (match->mux_id_valid && match->mux_id > U8_MAX) ||
		    spec[i].hashable > 1 || !ipa_qmi_filter_eq_valid(&match->eq)) {
			ret = -EINVAL;
			goto err_free;
		}

		prop->ip = match->ip;
		prop->eq = match->eq;
		prop->action = match->action;
		if (match->route_index_valid)
			prop->route_index = match->route_index;
		if (match->mux_id_valid)
			prop->mux_id = match->mux_id;
		prop->rule_id = spec[i].rule_id;
		prop->hashable = spec[i].hashable;
		notify->rule_id[i] = prop->rule_id;
	}

	for (u32 i = 0; req->xlat_valid && i < req->xlat_count; i++) {
		if (req->xlat[i] >= count) {
			ret = -EINVAL;
			goto err_free;
		}
		rules->rule[req->xlat[i]].xlat = 1;
	}
	for (u32 i = 0; req->firewall_valid && i < req->firewall_count; i++) {
		if (req->firewall[i] >= count) {
			ret = -EINVAL;
			goto err_free;
		}
		rules->rule[req->firewall[i]].replicate = 1;
	}

	ret = ipa_ipacm_install_modem_rules(ipa, rules->rule, count);
	if (ret)
		goto err_free;

	ipa_qmi_publish_rules(&ipa->qmi, rules);
	return 0;

err_free:
	kvfree(rules);
	return ret;
}

static void ipa_server_install_filter(struct qmi_handle *qmi,
				      struct sockaddr_qrtr *sq,
				      struct qmi_txn *txn, const void *decoded)
{
	const struct ipa_qmi_install_filter_req *req = decoded;
	struct ipa_qmi_filter_installed_req *notify;
	struct ipa_qmi_install_filter_rsp rsp = {};
	struct ipa_qmi_ipacm *ctx;
	struct sockaddr_qrtr modem;
	struct ipa_qmi *ipa_qmi;
	struct ipa *ipa;
	int ret;

	ipa_qmi = container_of(qmi, struct ipa_qmi, server_handle);
	ipa = container_of(ipa_qmi, struct ipa, qmi);
	ctx = READ_ONCE(ipa_qmi->ipacm);
	if (!ctx || !READ_ONCE(ctx->ipa))
		return;
	if (!ipa_qmi_get_modem(ipa_qmi, &modem, false) ||
	    modem.sq_node != sq->sq_node || sq->sq_node == qmi->sq.sq_node)
		return;

	notify = kzalloc_obj(*notify);
	ret = notify ? ipa_qmi_store_modem_rules(ipa, req, notify) : -ENOMEM;
	if (ret) {
		rsp.rsp.result = QMI_RESULT_FAILURE_V01;
		if (ret == -EINVAL)
			rsp.rsp.error = QMI_ERR_MALFORMED_MSG_V01;
		else if (ret == -ENOMEM)
			rsp.rsp.error = QMI_ERR_NO_MEMORY_V01;
		else
			rsp.rsp.error = QMI_ERR_INTERNAL_V01;
		dev_err_ratelimited(ipa->dev, "installing modem IPA filters: %pe\n",
				    ERR_PTR(ret));
	} else if (req->rule_ex_valid) {
		rsp.rule_id_valid = 1;
		rsp.rule_id_count = notify->rule_id_count;
		memcpy(rsp.rule_id, notify->rule_id,
		       rsp.rule_id_count * sizeof(rsp.rule_id[0]));
	}

	ret = qmi_send_response(qmi, sq, txn, IPA_QMI_INSTALL_FILTER_RULE,
				IPA_QMI_INSTALL_FILTER_RSP_SZ,
				ipa_qmi_install_filter_rsp_ei, &rsp);
	if (!ret && rsp.rsp.result == QMI_RESULT_SUCCESS_V01)
		ret = ipa_qmi_notify_filter(ipa_qmi, &modem, notify);
	if (ret)
		dev_err_ratelimited(ipa->dev, "reporting modem IPA filters: %pe\n",
				    ERR_PTR(ret));

	kfree(notify);
}

enum ipa_qmi_server_handler {
	IPA_QMI_SERVER_WITH_IPACM,
	IPA_QMI_SERVER_NATIVE,
};

static const struct qmi_msg_handler ipa_server_msg_handlers[] = {
	[IPA_QMI_SERVER_WITH_IPACM] = {
		.type		= QMI_REQUEST,
		.msg_id		= IPA_QMI_INSTALL_FILTER_RULE,
		.ei		= ipa_qmi_install_filter_req_ei,
		.decoded_size	= sizeof(struct ipa_qmi_install_filter_req),
		.fn		= ipa_server_install_filter,
	},
	[IPA_QMI_SERVER_NATIVE] = {
		.type		= QMI_REQUEST,
		.msg_id		= IPA_QMI_INDICATION_REGISTER,
		.ei		= ipa_indication_register_req_ei,
		.decoded_size	= IPA_QMI_INDICATION_REGISTER_REQ_SZ,
		.fn		= ipa_server_indication_register,
	},
	{
		.type		= QMI_REQUEST,
		.msg_id		= IPA_QMI_DRIVER_INIT_COMPLETE,
		.ei		= ipa_driver_init_complete_req_ei,
		.decoded_size	= IPA_QMI_DRIVER_INIT_COMPLETE_REQ_SZ,
		.fn		= ipa_server_driver_init_complete,
	},
	{ },
};

/* Handle an INIT_DRIVER response message from the modem. */
static void ipa_client_init_driver(struct qmi_handle *qmi,
				   struct sockaddr_qrtr *sq,
				   struct qmi_txn *txn, const void *decoded)
{
	const struct ipa_init_modem_driver_rsp *rsp = decoded;

	txn->result = rsp->rsp.result == QMI_RESULT_SUCCESS_V01 ? 0 : -EREMOTEIO;
	complete(&txn->completion);
}

/* The client handles one response message type sent by the modem. */
static const struct qmi_msg_handler ipa_client_msg_handlers[] = {
	{
		.type		= QMI_RESPONSE,
		.msg_id		= IPA_QMI_INIT_DRIVER,
		.ei		= ipa_init_modem_driver_rsp_ei,
		.decoded_size	= IPA_QMI_INIT_DRIVER_RSP_SZ,
		.fn		= ipa_client_init_driver,
	},
	{ },
};

/* Return a pointer to an init modem driver request structure, which contains
 * configuration parameters for the modem.  The modem may be started multiple
 * times, but generally these parameters don't change so we can reuse the
 * request structure once it's initialized.  The only exception is the
 * skip_uc_load field, which will be set only after the microcontroller has
 * reported it has completed its initialization.
 */
static const struct ipa_init_modem_driver_req *
init_modem_driver_req(struct ipa_qmi *ipa_qmi)
{
	struct ipa *ipa = container_of(ipa_qmi, struct ipa, qmi);
	u32 modem_route_count = ipa->modem_route_count;
	static struct ipa_init_modem_driver_req req;
	const struct ipa_mem *mem;

	/* OnePlus sets the SSR flag only after uC initialization. */
	req.skip_uc_load = READ_ONCE(ipa->uc_loaded);
	req.skip_uc_load_valid = req.skip_uc_load || !oneplus_sm8150_machine();

	/* We only have to initialize most of it once */
	if (req.platform_type_valid)
		return &req;

	req.platform_type_valid = 1;
	req.platform_type = IPA_QMI_PLATFORM_TYPE_MSM_ANDROID;

	mem = ipa_mem_find(ipa, IPA_MEM_MODEM_HEADER);
	if (mem->size) {
		req.hdr_tbl_info_valid = 1;
		req.hdr_tbl_info.start = ipa->mem_offset + mem->offset;
		req.hdr_tbl_info.end = req.hdr_tbl_info.start + mem->size - 1;
	}

	mem = ipa_mem_find(ipa, IPA_MEM_V4_ROUTE);
	req.v4_route_tbl_info_valid = 1;
	req.v4_route_tbl_info.start = ipa->mem_offset + mem->offset;
	req.v4_route_tbl_info.end = modem_route_count - 1;

	mem = ipa_mem_find(ipa, IPA_MEM_V6_ROUTE);
	req.v6_route_tbl_info_valid = 1;
	req.v6_route_tbl_info.start = ipa->mem_offset + mem->offset;
	req.v6_route_tbl_info.end = modem_route_count - 1;

	mem = ipa_mem_find(ipa, IPA_MEM_V4_FILTER);
	req.v4_filter_tbl_start_valid = 1;
	req.v4_filter_tbl_start = ipa->mem_offset + mem->offset;

	mem = ipa_mem_find(ipa, IPA_MEM_V6_FILTER);
	req.v6_filter_tbl_start_valid = 1;
	req.v6_filter_tbl_start = ipa->mem_offset + mem->offset;

	mem = ipa_mem_find(ipa, IPA_MEM_MODEM);
	if (mem->size) {
		req.modem_mem_info_valid = 1;
		req.modem_mem_info.start = ipa->mem_offset + mem->offset;
		req.modem_mem_info.size = mem->size;
	}

	req.ctrl_comm_dest_end_pt_valid = 1;
	req.ctrl_comm_dest_end_pt =
		ipa->name_map[IPA_ENDPOINT_AP_MODEM_RX]->endpoint_id;

	/* skip_uc_load_valid and skip_uc_load are set above */

	mem = ipa_mem_find(ipa, IPA_MEM_MODEM_PROC_CTX);
	if (mem->size) {
		req.hdr_proc_ctx_tbl_info_valid = 1;
		req.hdr_proc_ctx_tbl_info.start =
			ipa->mem_offset + mem->offset;
		req.hdr_proc_ctx_tbl_info.end =
			req.hdr_proc_ctx_tbl_info.start + mem->size - 1;
	}

	/* Nothing to report for the compression table (zip_tbl_info) */

	mem = ipa_mem_find(ipa, IPA_MEM_V4_ROUTE_HASHED);
	if (mem->size) {
		req.v4_hash_route_tbl_info_valid = 1;
		req.v4_hash_route_tbl_info.start =
				ipa->mem_offset + mem->offset;
		req.v4_hash_route_tbl_info.end = modem_route_count - 1;
	}

	mem = ipa_mem_find(ipa, IPA_MEM_V6_ROUTE_HASHED);
	if (mem->size) {
		req.v6_hash_route_tbl_info_valid = 1;
		req.v6_hash_route_tbl_info.start =
			ipa->mem_offset + mem->offset;
		req.v6_hash_route_tbl_info.end = modem_route_count - 1;
	}

	mem = ipa_mem_find(ipa, IPA_MEM_V4_FILTER_HASHED);
	if (mem->size) {
		req.v4_hash_filter_tbl_start_valid = 1;
		req.v4_hash_filter_tbl_start = ipa->mem_offset + mem->offset;
	}

	mem = ipa_mem_find(ipa, IPA_MEM_V6_FILTER_HASHED);
	if (mem->size) {
		req.v6_hash_filter_tbl_start_valid = 1;
		req.v6_hash_filter_tbl_start = ipa->mem_offset + mem->offset;
	}

	/* The stats fields are only valid for IPA v4.0+ */
	if (ipa->version >= IPA_VERSION_4_0) {
		mem = ipa_mem_find(ipa, IPA_MEM_STATS_QUOTA_MODEM);
		if (mem->size) {
			req.hw_stats_quota_base_addr_valid = 1;
			req.hw_stats_quota_base_addr =
				ipa->mem_offset + mem->offset;
			req.hw_stats_quota_size_valid = 1;
			req.hw_stats_quota_size = mem->size;
		}

		/* If the DROP stats region is defined, include it */
		mem = ipa_mem_find(ipa, IPA_MEM_STATS_DROP);
		if (mem && mem->size) {
			req.hw_stats_drop_base_addr_valid = 1;
			req.hw_stats_drop_base_addr =
				ipa->mem_offset + mem->offset;
			req.hw_stats_drop_size_valid = 1;
			req.hw_stats_drop_size = mem->size;
		}
	}

	return &req;
}

/* Send an INIT_DRIVER request to the modem, and wait for it to complete. */
static void ipa_client_init_driver_work(struct work_struct *work)
{
	unsigned long timeout = msecs_to_jiffies(QMI_INIT_DRIVER_TIMEOUT);
	const struct ipa_init_modem_driver_req *req;
	struct sockaddr_qrtr sq;
	struct ipa_qmi *ipa_qmi;
	struct qmi_handle *qmi;
	struct qmi_txn txn;
	struct device *dev;
	struct ipa *ipa;
	int ret;

	ipa_qmi = container_of(work, struct ipa_qmi, init_driver_work);
	qmi = &ipa_qmi->client_handle;

	ipa = container_of(ipa_qmi, struct ipa, qmi);
	dev = ipa->dev;

	if (!ipa_qmi_get_modem(ipa_qmi, &sq, false))
		return;

	ret = qmi_txn_init(qmi, &txn, NULL, NULL);
	if (ret < 0) {
		dev_err(dev, "error %d preparing init driver request\n", ret);
		return;
	}

	req = init_modem_driver_req(ipa_qmi);
	dev_notice_once(dev, "INIT_DRIVER to modem server %u:%u\n",
			sq.sq_node, sq.sq_port);
	ret = qmi_send_request(qmi, &sq, &txn,
			       IPA_QMI_INIT_DRIVER, IPA_QMI_INIT_DRIVER_REQ_SZ,
			       ipa_init_modem_driver_req_ei, req);
	if (ret) {
		qmi_txn_cancel(&txn);
		dev_err(dev, "error %d sending init driver request\n", ret);
		return;
	}

	ret = qmi_txn_wait(&txn, timeout);
	if (ret) {
		dev_err(dev, "error %d awaiting init driver response\n", ret);
		return;
	}

	scoped_guard(spinlock, &ipa_qmi->modem_lock) {
		if (ipa_qmi->stopping ||
		    ipa_qmi->modem_sq.sq_family != sq.sq_family ||
		    ipa_qmi->modem_sq.sq_node != sq.sq_node ||
		    ipa_qmi->modem_sq.sq_port != sq.sq_port)
			return;
		WRITE_ONCE(ipa_qmi->modem_ready, true);
	}
	ipa_qmi_ready(ipa_qmi);
}

/* The modem server is now available.  We will send an INIT_DRIVER request
 * to the modem, but can't wait for it to complete in this callback thread.
 * Schedule a worker on the global workqueue to do that for us.
 */
static int
ipa_client_new_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct ipa_qmi *ipa_qmi;

	ipa_qmi = container_of(qmi, struct ipa_qmi, client_handle);

	guard(spinlock)(&ipa_qmi->modem_lock);
	if (ipa_qmi->stopping)
		return -ESHUTDOWN;

	ipa_qmi->modem_sq.sq_family = AF_QIPCRTR;
	ipa_qmi->modem_sq.sq_node = svc->node;
	ipa_qmi->modem_sq.sq_port = svc->port;
	WRITE_ONCE(ipa_qmi->modem_ready, false);
	schedule_work(&ipa_qmi->init_driver_work);

	return 0;
}

static const struct qmi_ops ipa_client_ops = {
	.new_server	= ipa_client_new_server,
};

/* Set up for QMI message exchange */
int ipa_qmi_setup(struct ipa *ipa)
{
	struct ipa_qmi *ipa_qmi = &ipa->qmi;
	bool ipacm = ipa->wdi2 && oneplus_sm8150_machine();
	const struct qmi_msg_handler *server_handlers;
	size_t client_size, server_size;
	int ret;

	spin_lock_init(&ipa_qmi->modem_lock);
	mutex_init(&ipa_qmi->indication_lock);
	ipa_qmi->initial_boot = true;
	ipa_qmi->stopping = false;

	client_size = ipacm ? max_t(size_t, IPA_QMI_INSTALL_FILTER_EX_RSP_SZ,
				    IPA_QMI_GET_DATA_STATS_RSP_SZ) :
			      IPA_QMI_CLIENT_MAX_RCV_SZ;
	server_size = ipacm ? IPA_QMI_INSTALL_FILTER_REQ_SZ :
			     IPA_QMI_SERVER_MAX_RCV_SZ;
	server_handlers = &ipa_server_msg_handlers[ipacm ?
				IPA_QMI_SERVER_WITH_IPACM : IPA_QMI_SERVER_NATIVE];

	ret = qmi_handle_init(&ipa_qmi->server_handle, server_size,
			      &ipa_server_ops, server_handlers);
	if (ret)
		return ret;

	ret = qmi_handle_init(&ipa_qmi->client_handle, client_size,
			      &ipa_client_ops, ipa_client_msg_handlers);
	if (ret)
		goto err_server_handle_release;

	/* We need this ready before the service lookup is added. */
	INIT_WORK(&ipa_qmi->init_driver_work, ipa_client_init_driver_work);

	if (ipacm) {
		ret = ipa_qmi_ipacm_start(ipa);
		if (ret)
			dev_warn(ipa->dev, "registering IPA WAN control: %pe\n",
				 ERR_PTR(ret));
	}

	ret = qmi_add_server(&ipa_qmi->server_handle, IPA_HOST_SERVICE_SVC_ID,
			     IPA_HOST_SVC_VERS, IPA_HOST_SERVICE_INS_ID);
	if (ret)
		goto err_teardown;

	ret = qmi_add_lookup(&ipa_qmi->client_handle, IPA_MODEM_SERVICE_SVC_ID,
			     IPA_MODEM_SVC_VERS, IPA_MODEM_SERVICE_INS_ID);
	if (ret)
		goto err_teardown;

	return 0;

err_teardown:
	ipa_qmi_teardown(ipa);
	return ret;

err_server_handle_release:
	qmi_handle_release(&ipa_qmi->server_handle);
	memset(&ipa_qmi->server_handle, 0, sizeof(ipa_qmi->server_handle));
	return ret;
}

/* Tear down IPA QMI handles */
void ipa_qmi_teardown(struct ipa *ipa)
{
	struct ipa_qmi *ipa_qmi = &ipa->qmi;
	struct ipa_qmi_ipacm *ctx = READ_ONCE(ipa_qmi->ipacm);

	ipa_qmi_ipacm_stop(ipa);
	scoped_guard(spinlock, &ipa_qmi->modem_lock)
		ipa_qmi->stopping = true;

	cancel_work_sync(&ipa_qmi->init_driver_work);

	/* Filter requests handled on the server may use the client socket. */
	qmi_handle_release(&ipa_qmi->server_handle);
	memset(&ipa_qmi->server_handle, 0, sizeof(ipa_qmi->server_handle));

	qmi_handle_release(&ipa_qmi->client_handle);
	memset(&ipa_qmi->client_handle, 0, sizeof(ipa_qmi->client_handle));

	ipa_qmi_publish_rules(ipa_qmi, NULL);
	WRITE_ONCE(ipa_qmi->ipacm, NULL);
	if (ctx)
		kref_put(&ctx->ref, ipa_qmi_ipacm_free);
}
