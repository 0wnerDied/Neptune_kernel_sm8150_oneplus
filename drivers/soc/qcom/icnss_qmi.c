// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2020, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "icnss_qmi: " fmt

#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/net.h>
#include <linux/pstore_ram.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/string.h>
#include <soc/qcom/icnss.h>

#include "icnss_private.h"
#include "icnss_qmi.h"
#include "wlan_firmware_service_v01.h"

#define WLFW_TIMEOUT				msecs_to_jiffies(3000)
#define WLFW_CLIENT_ID				0x4b4e454c
#define QMI_ERR_PLAT_CCPM_CLK_INIT_FAILED	0x77

static int icnss_qmi_send_sync(struct icnss_priv *priv, unsigned int msg_id,
			       size_t max_len,
			       const struct qmi_elem_info *req_ei,
			       const void *req,
			       const struct qmi_elem_info *resp_ei, void *resp,
			       const struct qmi_response_type_v01 *resp_hdr,
			       const char *name)
{
	struct qmi_txn txn;
	int ret;

	if (!priv)
		return -ENODEV;

	ret = qmi_txn_init(&priv->qmi, &txn, resp_ei, resp);
	if (ret < 0) {
		pr_err("%s: failed to init QMI txn: %d\n", name, ret);
		return ret;
	}

	ret = qmi_send_request(&priv->qmi, NULL, &txn, msg_id, max_len,
			       req_ei, req);
	if (ret < 0) {
		qmi_txn_cancel(&txn);
		pr_err("%s: failed to send QMI request: %d\n", name, ret);
		return ret;
	}

	if (msg_id == QMI_WLFW_CAP_REQ_V01)
		ramoops_boot_progress("WLFW sent CAP\n");

	ret = qmi_txn_wait(&txn, WLFW_TIMEOUT);
	if (ret < 0) {
		pr_err("%s: QMI response wait failed: %d\n", name, ret);
		return ret;
	}

	if (resp_hdr->result != QMI_RESULT_SUCCESS_V01) {
		pr_err("%s: QMI request rejected: result=%d error=%d\n",
		       name, resp_hdr->result, resp_hdr->error);
		return -resp_hdr->result;
	}

	return 0;
}

int wlfw_msa_mem_info_send_sync_msg(struct icnss_priv *priv)
{
	struct wlfw_msa_info_req_msg_v01 req = {};
	struct wlfw_msa_info_resp_msg_v01 resp = {};
	u64 max_mapped_addr;
	u32 i;
	int ret;

	static_assert(WLFW_MAX_NUM_MEMORY_REGIONS ==
		      QMI_WLFW_MAX_NUM_MEMORY_REGIONS_V01);

	if (!priv)
		return -ENODEV;

	req.msa_addr = priv->msa_pa;
	req.size = priv->msa_mem_size;

	ret = icnss_qmi_send_sync(priv, QMI_WLFW_MSA_INFO_REQ_V01,
				  WLFW_MSA_INFO_REQ_MSG_V01_MAX_MSG_LEN,
				  icnss_wlfw_msa_info_req_msg_v01_ei, &req,
				  icnss_wlfw_msa_info_resp_msg_v01_ei, &resp,
				  &resp.resp, "MSA mem info");
	if (ret)
		return ret;

	if (resp.mem_region_info_len > ARRAY_SIZE(priv->mem_region)) {
		pr_err("invalid MSA memory region count: %u\n",
		       resp.mem_region_info_len);
		return -EINVAL;
	}

	max_mapped_addr = priv->msa_pa + priv->msa_mem_size;
	for (i = 0; i < resp.mem_region_info_len; i++) {
		u64 addr = resp.mem_region_info[i].region_addr;
		u32 size = resp.mem_region_info[i].size;

		if (addr < priv->msa_pa || addr >= max_mapped_addr ||
		    size > max_mapped_addr - addr) {
			pr_err("MSA region %u out of range: addr=%#llx size=%#x\n",
			       i, addr, size);
			memset(priv->mem_region, 0, sizeof(priv->mem_region));
			priv->nr_mem_region = 0;
			return -EINVAL;
		}

		priv->mem_region[i].reg_addr = addr;
		priv->mem_region[i].size = size;
		priv->mem_region[i].secure_flag =
			resp.mem_region_info[i].secure_flag;
		pr_debug("MSA region %u: addr=%#llx size=%#x secure=%u\n",
			 i, addr, size, priv->mem_region[i].secure_flag);
	}

	priv->nr_mem_region = resp.mem_region_info_len;
	return 0;
}

int wlfw_msa_ready_send_sync_msg(struct icnss_priv *priv)
{
	struct wlfw_msa_ready_req_msg_v01 req = {};
	struct wlfw_msa_ready_resp_msg_v01 resp = {};

	return icnss_qmi_send_sync(priv, QMI_WLFW_MSA_READY_REQ_V01,
				   WLFW_MSA_READY_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_msa_ready_req_msg_v01_ei, &req,
				   icnss_wlfw_msa_ready_resp_msg_v01_ei, &resp,
				   &resp.resp, "MSA ready");
}

int wlfw_ind_register_send_sync_msg(struct icnss_priv *priv, bool *fw_ready)
{
	struct wlfw_ind_register_req_msg_v01 req = {
		.client_id_valid = 1,
		.client_id = WLFW_CLIENT_ID,
		.fw_ready_enable_valid = 1,
		.fw_ready_enable = 1,
		.msa_ready_enable_valid = 1,
		.msa_ready_enable = 1,
		.pin_connect_result_enable_valid = 1,
		.pin_connect_result_enable = 1,
	};
	struct wlfw_ind_register_resp_msg_v01 resp = {};
	int ret;

	if (test_bit(FW_REJUVENATE_ENABLE, &quirks)) {
		req.rejuvenate_enable_valid = 1;
		req.rejuvenate_enable = 1;
	}

	ret = icnss_qmi_send_sync(priv, QMI_WLFW_IND_REGISTER_REQ_V01,
				  WLFW_IND_REGISTER_REQ_MSG_V01_MAX_MSG_LEN,
				  icnss_wlfw_ind_register_req_msg_v01_ei, &req,
				  icnss_wlfw_ind_register_resp_msg_v01_ei,
				  &resp, &resp.resp, "ind register");
	if (ret)
		return ret;

	*fw_ready = resp.fw_status_valid && (resp.fw_status & QMI_WLFW_FW_READY_V01);
	if (resp.fw_status_valid)
		ramoops_boot_progress("WLFW registration status=%#llx\n", resp.fw_status);

	if (resp.fw_status_valid &&
	    (resp.fw_status & QMI_WLFW_ALREADY_REGISTERED_V01)) {
		pr_debug("WLFW already registered\n");
		return -EALREADY;
	}

	return 0;
}

int wlfw_cap_send_sync_msg(struct icnss_priv *priv)
{
	struct wlfw_cap_req_msg_v01 req = {};
	struct wlfw_cap_resp_msg_v01 *resp __free(kfree) = NULL;
	int ret;

	if (!priv)
		return -ENODEV;

	resp = kzalloc(sizeof(*resp), GFP_KERNEL);
	if (!resp)
		return -ENOMEM;

	ret = icnss_qmi_send_sync(priv, QMI_WLFW_CAP_REQ_V01,
				  WLFW_CAP_REQ_MSG_V01_MAX_MSG_LEN,
				  icnss_wlfw_cap_req_msg_v01_ei, &req,
				  icnss_wlfw_cap_resp_msg_v01_ei, resp,
				  &resp->resp, "capability");
	if (ret) {
		ramoops_boot_progress("WLFW CAP failed result=%d error=%u\n",
				      ret, resp->resp.error);
		if (resp->resp.result != QMI_RESULT_SUCCESS_V01 &&
		    resp->resp.error == QMI_ERR_PLAT_CCPM_CLK_INIT_FAILED)
			pr_err("RF card not present\n");
		return ret;
	}

	if (resp->chip_info_valid) {
		priv->chip_info.chip_id = resp->chip_info.chip_id;
		priv->chip_info.chip_family = resp->chip_info.chip_family;
	}
	priv->board_id = resp->board_info_valid ? resp->board_info.board_id : 0xFF;
	if (resp->soc_info_valid)
		priv->soc_id = resp->soc_info.soc_id;
	if (resp->fw_version_info_valid) {
		priv->fw_version_info.fw_version =
			resp->fw_version_info.fw_version;
		strscpy(priv->fw_version_info.fw_build_timestamp,
			resp->fw_version_info.fw_build_timestamp,
			sizeof(priv->fw_version_info.fw_build_timestamp));
	}

	ramoops_boot_progress("WLFW CAP chip=%#x board=%#x soc=%#x fw=%#x\n",
			      priv->chip_info.chip_id, priv->board_id, priv->soc_id,
			      priv->fw_version_info.fw_version);
	pr_debug("cap: chip=%#x family=%#x board=%#x soc=%#x fw=%#x ts=%s\n",
		 priv->chip_info.chip_id, priv->chip_info.chip_family,
		 priv->board_id, priv->soc_id,
		 priv->fw_version_info.fw_version,
		 priv->fw_version_info.fw_build_timestamp);

	return 0;
}

static int wlfw_wlan_mode_send_sync_msg(struct icnss_priv *priv,
					enum wlfw_driver_mode_enum_v01 mode)
{
	struct wlfw_wlan_mode_req_msg_v01 req = {
		.mode = mode,
		.hw_debug_valid = 1,
		.hw_debug = !!test_bit(HW_DEBUG_ENABLE, &quirks),
	};
	struct wlfw_wlan_mode_resp_msg_v01 resp = {};
	int ret;

	if (!priv)
		return -ENODEV;

	/* Firmware cannot process WLAN OFF while PD restart is in progress. */
	if (test_bit(ICNSS_PD_RESTART, &priv->state) && mode == QMI_WLFW_OFF_V01)
		return 0;

	ret = icnss_qmi_send_sync(priv, QMI_WLFW_WLAN_MODE_REQ_V01,
				  WLFW_WLAN_MODE_REQ_MSG_V01_MAX_MSG_LEN,
				  icnss_wlfw_wlan_mode_req_msg_v01_ei, &req,
				  icnss_wlfw_wlan_mode_resp_msg_v01_ei, &resp,
				  &resp.resp, "WLAN mode");
	if (ret) {
		if (resp.resp.result != QMI_RESULT_SUCCESS_V01 &&
		    resp.resp.error == QMI_ERR_PLAT_CCPM_CLK_INIT_FAILED)
			pr_err("WLAN mode rejected: CCPM clk init failed\n");
		return ret;
	}

	assign_bit(ICNSS_MODE_ON, &priv->state, mode != QMI_WLFW_OFF_V01);
	return 0;
}

static int wlfw_wlan_cfg_send_sync_msg(struct icnss_priv *priv,
				       const struct wlfw_wlan_cfg_req_msg_v01 *req)
{
	struct wlfw_wlan_cfg_resp_msg_v01 resp = {};

	return icnss_qmi_send_sync(priv, QMI_WLFW_WLAN_CFG_REQ_V01,
				   WLFW_WLAN_CFG_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_wlan_cfg_req_msg_v01_ei, req,
				   icnss_wlfw_wlan_cfg_resp_msg_v01_ei, &resp,
				   &resp.resp, "WLAN config");
}

int wlfw_send_modem_shutdown_msg(struct icnss_priv *priv)
{
	struct wlfw_shutdown_req_msg_v01 req = {
		.shutdown_valid = 1,
		.shutdown = 1,
	};
	struct wlfw_shutdown_resp_msg_v01 resp = {};

	return icnss_qmi_send_sync(priv, QMI_WLFW_SHUTDOWN_REQ_V01,
				   WLFW_SHUTDOWN_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_shutdown_req_msg_v01_ei, &req,
				   icnss_wlfw_shutdown_resp_msg_v01_ei, &resp,
				   &resp.resp, "modem shutdown");
}

int wlfw_ini_send_sync_msg(struct icnss_priv *priv, u8 fw_log_mode)
{
	struct wlfw_ini_req_msg_v01 req = {
		.enablefwlog_valid = 1,
		.enablefwlog = fw_log_mode,
	};
	struct wlfw_ini_resp_msg_v01 resp = {};

	return icnss_qmi_send_sync(priv, QMI_WLFW_INI_REQ_V01,
				   WLFW_INI_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_ini_req_msg_v01_ei, &req,
				   icnss_wlfw_ini_resp_msg_v01_ei, &resp,
				   &resp.resp, "INI");
}

int wlfw_athdiag_read_send_sync_msg(struct icnss_priv *priv, u32 offset,
				    u32 mem_type, u32 data_len, u8 *data)
{
	struct wlfw_athdiag_read_req_msg_v01 req = {
		.offset = offset,
		.mem_type = mem_type,
		.data_len = data_len,
	};
	struct wlfw_athdiag_read_resp_msg_v01 *resp __free(kfree) = NULL;
	int ret;

	if (!priv)
		return -ENODEV;
	if (!data || !data_len || data_len > sizeof(resp->data))
		return -EINVAL;

	resp = kzalloc(sizeof(*resp), GFP_KERNEL);
	if (!resp)
		return -ENOMEM;

	ret = icnss_qmi_send_sync(priv, QMI_WLFW_ATHDIAG_READ_REQ_V01,
				  WLFW_ATHDIAG_READ_REQ_MSG_V01_MAX_MSG_LEN,
				  icnss_wlfw_athdiag_read_req_msg_v01_ei, &req,
				  icnss_wlfw_athdiag_read_resp_msg_v01_ei, resp,
				  &resp->resp, "athdiag read");
	if (ret)
		return ret;

	if (!resp->data_valid || resp->data_len < data_len) {
		pr_err("athdiag read invalid data: valid=%u len=%u expected=%u\n",
		       resp->data_valid, resp->data_len, data_len);
		return -EINVAL;
	}

	memcpy(data, resp->data, data_len);
	return 0;
}

int wlfw_athdiag_write_send_sync_msg(struct icnss_priv *priv, u32 offset,
				     u32 mem_type, u32 data_len,
				     const u8 *data)
{
	struct wlfw_athdiag_write_req_msg_v01 *req __free(kfree) = NULL;
	struct wlfw_athdiag_write_resp_msg_v01 resp = {};

	if (!priv)
		return -ENODEV;
	if (!data || !data_len || data_len > sizeof(req->data))
		return -EINVAL;

	req = kzalloc(sizeof(*req), GFP_KERNEL);
	if (!req)
		return -ENOMEM;

	req->offset = offset;
	req->mem_type = mem_type;
	req->data_len = data_len;
	memcpy(req->data, data, data_len);

	return icnss_qmi_send_sync(priv, QMI_WLFW_ATHDIAG_WRITE_REQ_V01,
				   WLFW_ATHDIAG_WRITE_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_athdiag_write_req_msg_v01_ei, req,
				   icnss_wlfw_athdiag_write_resp_msg_v01_ei,
				   &resp, &resp.resp, "athdiag write");
}

int wlfw_rejuvenate_ack_send_sync_msg(struct icnss_priv *priv)
{
	struct wlfw_rejuvenate_ack_req_msg_v01 req = {};
	struct wlfw_rejuvenate_ack_resp_msg_v01 resp = {};

	return icnss_qmi_send_sync(priv, QMI_WLFW_REJUVENATE_ACK_REQ_V01,
				   WLFW_REJUVENATE_ACK_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_rejuvenate_ack_req_msg_v01_ei,
				   &req,
				   icnss_wlfw_rejuvenate_ack_resp_msg_v01_ei,
				   &resp, &resp.resp, "rejuvenate ack");
}

int wlfw_dynamic_feature_mask_send_sync_msg(struct icnss_priv *priv, u64 mask)
{
	struct wlfw_dynamic_feature_mask_req_msg_v01 req = {
		.mask_valid = 1,
		.mask = mask,
	};
	struct wlfw_dynamic_feature_mask_resp_msg_v01 resp = {};

	if (!priv)
		return -ENODEV;
	if (!test_bit(ICNSS_WLFW_CONNECTED, &priv->state))
		return -EINVAL;
	if (!test_bit(FW_REJUVENATE_ENABLE, &quirks))
		return 0;

	return icnss_qmi_send_sync(priv, QMI_WLFW_DYNAMIC_FEATURE_MASK_REQ_V01,
				   WLFW_DYNAMIC_FEATURE_MASK_REQ_MSG_V01_MAX_MSG_LEN,
				   icnss_wlfw_dynamic_feature_mask_req_msg_v01_ei,
				   &req,
				   icnss_wlfw_dynamic_feature_mask_resp_msg_v01_ei,
				   &resp, &resp.resp, "dynamic feature mask");
}

static void fw_ready_ind_cb(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			    struct qmi_txn *txn, const void *data)
{
	struct icnss_priv *priv = container_of(qmi, struct icnss_priv, qmi);

	if (!txn) {
		pr_err("spurious FW ready indication\n");
		return;
	}

	ramoops_boot_progress("WLFW received FW_READY\n");
	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_FW_READY_IND, 0, NULL);
}

static void msa_ready_ind_cb(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			     struct qmi_txn *txn, const void *data)
{
	if (!txn) {
		pr_err("spurious MSA ready indication\n");
		return;
	}

	ramoops_boot_progress("WLFW received MSA_READY\n");
	pr_debug("received MSA ready indication\n");
}

static void pin_connect_result_ind_cb(struct qmi_handle *qmi,
				      struct sockaddr_qrtr *sq,
				      struct qmi_txn *txn, const void *data)
{
	const struct wlfw_pin_connect_result_ind_msg_v01 *ind = data;

	if (!txn) {
		pr_err("spurious pin connect result indication\n");
		return;
	}

	ramoops_boot_progress("WLFW pins valid=%u/%u/%u pwr=%#x phy_io=%#x rf=%#x\n",
			      ind->pwr_pin_result_valid, ind->phy_io_pin_result_valid,
			      ind->rf_pin_result_valid,
			      ind->pwr_pin_result_valid ? ind->pwr_pin_result : 0,
			      ind->phy_io_pin_result_valid ? ind->phy_io_pin_result : 0,
			      ind->rf_pin_result_valid ? ind->rf_pin_result : 0);
	pr_debug("pin connect: pwr=%#x phy_io=%#x rf=%#x\n",
		 ind->pwr_pin_result_valid ? ind->pwr_pin_result : 0,
		 ind->phy_io_pin_result_valid ? ind->phy_io_pin_result : 0,
		 ind->rf_pin_result_valid ? ind->rf_pin_result : 0);
}

static void rejuvenate_ind_cb(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			      struct qmi_txn *txn, const void *data)
{
	struct icnss_priv *priv = container_of(qmi, struct icnss_priv, qmi);
	const struct wlfw_rejuvenate_ind_msg_v01 *ind = data;
	const union icnss_event_data event = {
		.pd_down = {
			.crashed = true,
			.fw_rejuvenate = true,
		},
	};
	struct icnss_uevent_fw_down_data fw_down = { .crashed = true };

	if (!txn) {
		pr_err("spurious rejuvenate indication\n");
		return;
	}

	pr_info("FW rejuvenate: cause=%#x subsys=%#x line=%u fn=%.*s\n",
		ind->cause_for_rejuvenation_valid ? ind->cause_for_rejuvenation : 0,
		ind->requesting_sub_system_valid ? ind->requesting_sub_system : 0,
		ind->line_number_valid ? ind->line_number : 0,
		QMI_WLFW_FUNCTION_NAME_LEN_V01,
		ind->function_name_valid ? ind->function_name : "");

	set_bit(ICNSS_REJUVENATE, &priv->state);
	icnss_call_driver_uevent(priv, ICNSS_UEVENT_FW_DOWN, &fw_down);
	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_PD_SERVICE_DOWN,
				0, &event);
}

static const struct qmi_msg_handler wlfw_msg_handlers[] = {
	{
		.type = QMI_INDICATION,
		.msg_id = QMI_WLFW_FW_READY_IND_V01,
		.ei = icnss_wlfw_fw_ready_ind_msg_v01_ei,
		.decoded_size = sizeof(struct wlfw_fw_ready_ind_msg_v01),
		.fn = fw_ready_ind_cb,
	},
	{
		.type = QMI_INDICATION,
		.msg_id = QMI_WLFW_MSA_READY_IND_V01,
		.ei = icnss_wlfw_msa_ready_ind_msg_v01_ei,
		.decoded_size = sizeof(struct wlfw_msa_ready_ind_msg_v01),
		.fn = msa_ready_ind_cb,
	},
	{
		.type = QMI_INDICATION,
		.msg_id = QMI_WLFW_PIN_CONNECT_RESULT_IND_V01,
		.ei = icnss_wlfw_pin_connect_result_ind_msg_v01_ei,
		.decoded_size = sizeof(struct wlfw_pin_connect_result_ind_msg_v01),
		.fn = pin_connect_result_ind_cb,
	},
	{
		.type = QMI_INDICATION,
		.msg_id = QMI_WLFW_REJUVENATE_IND_V01,
		.ei = icnss_wlfw_rejuvenate_ind_msg_v01_ei,
		.decoded_size = sizeof(struct wlfw_rejuvenate_ind_msg_v01),
		.fn = rejuvenate_ind_cb,
	},
	{}
};

int icnss_connect_to_fw_server(struct icnss_priv *priv,
			       const struct icnss_event_server_arrive_data *data)
{
	struct sockaddr_qrtr sq = {
		.sq_family = AF_QIPCRTR,
	};
	int ret;

	if (!priv)
		return -ENODEV;
	if (!data)
		return -EINVAL;

	sq.sq_node = data->node;
	sq.sq_port = data->port;

	scoped_guard(mutex, &priv->qmi.sock_lock) {
		if (priv->qmi.sock)
			ret = kernel_connect(priv->qmi.sock,
					     (struct sockaddr_unsized *)&sq,
					     sizeof(sq), 0);
		else
			ret = -ENOTCONN;
	}
	if (ret < 0) {
		pr_err("failed to connect to WLFW server: %d\n", ret);
		return ret;
	}

	pr_notice("QMI server connected, state 0x%lx\n", priv->state);
	return 0;
}

int icnss_clear_server(struct icnss_priv *priv)
{
	if (!priv)
		return -ENODEV;

	pr_info("QMI service disconnected, state 0x%lx\n", priv->state);
	clear_bit(ICNSS_WLFW_CONNECTED, &priv->state);
	return 0;
}

static int wlfw_new_server(struct qmi_handle *qmi, struct qmi_service *service)
{
	struct icnss_priv *priv = container_of(qmi, struct icnss_priv, qmi);
	const union icnss_event_data event = {
		.server_arrive = {
			.node = service->node,
			.port = service->port,
		},
	};

	pr_debug("WLFW server arrive: node %u port %u\n",
		 service->node, service->port);

	if (test_bit(ICNSS_MODEM_SHUTDOWN, &priv->state)) {
		pr_debug("WLFW server arrive ignored: modem is down\n");
		return -EINVAL;
	}

	return icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_SERVER_ARRIVE,
				       0, &event);
}

static void wlfw_del_server(struct qmi_handle *qmi, struct qmi_service *service)
{
	struct icnss_priv *priv = container_of(qmi, struct icnss_priv, qmi);

	pr_debug("WLFW server delete\n");
	set_bit(ICNSS_FW_DOWN, &priv->state);
	icnss_driver_event_post(priv, ICNSS_DRIVER_EVENT_SERVER_EXIT, 0, NULL);
}

static const struct qmi_ops wlfw_qmi_ops = {
	.new_server = wlfw_new_server,
	.del_server = wlfw_del_server,
};

int icnss_register_fw_service(struct icnss_priv *priv)
{
	int ret;

	ret = qmi_handle_init(&priv->qmi,
			      WLFW_BDF_DOWNLOAD_REQ_MSG_V01_MAX_MSG_LEN,
			      &wlfw_qmi_ops, wlfw_msg_handlers);
	if (ret < 0)
		return ret;

	ret = qmi_add_lookup(&priv->qmi, WLFW_SERVICE_ID_V01,
			     WLFW_SERVICE_VERS_V01, 0);
	if (ret)
		qmi_handle_release(&priv->qmi);

	return ret;
}

void icnss_unregister_fw_service(struct icnss_priv *priv)
{
	qmi_handle_release(&priv->qmi);
}

int icnss_send_wlan_enable_to_fw(struct icnss_priv *priv,
				 struct icnss_wlan_enable_cfg *config,
				 enum icnss_driver_mode mode,
				 const char *host_version)
{
	struct wlfw_wlan_cfg_req_msg_v01 *req;
	u32 i;
	int ret;

	static_assert(sizeof(req->shadow_reg[0]) ==
		      sizeof(config->shadow_reg_cfg[0]));

	if (mode == ICNSS_WALTEST || mode == ICNSS_CCPM)
		goto send_mode;

	if (!config || !host_version) {
		ret = -EINVAL;
		goto out;
	}

	req = kzalloc(sizeof(*req), GFP_KERNEL);
	if (!req) {
		ret = -ENOMEM;
		goto out;
	}

	req->host_version_valid = 1;
	strscpy(req->host_version, host_version, sizeof(req->host_version));

	req->tgt_cfg_valid = 1;
	req->tgt_cfg_len = config->ce_tgt_cfg ?
		min_t(u32, config->num_ce_tgt_cfg, WLFW_MAX_NUM_CE) : 0;
	for (i = 0; i < req->tgt_cfg_len; i++) {
		req->tgt_cfg[i].pipe_num = config->ce_tgt_cfg[i].pipe_num;
		req->tgt_cfg[i].pipe_dir = config->ce_tgt_cfg[i].pipe_dir;
		req->tgt_cfg[i].nentries = config->ce_tgt_cfg[i].nentries;
		req->tgt_cfg[i].nbytes_max = config->ce_tgt_cfg[i].nbytes_max;
		req->tgt_cfg[i].flags = config->ce_tgt_cfg[i].flags;
	}

	req->svc_cfg_valid = 1;
	req->svc_cfg_len = config->ce_svc_cfg ?
		min_t(u32, config->num_ce_svc_pipe_cfg, WLFW_MAX_NUM_SVC) : 0;
	for (i = 0; i < req->svc_cfg_len; i++) {
		req->svc_cfg[i].service_id = config->ce_svc_cfg[i].service_id;
		req->svc_cfg[i].pipe_dir = config->ce_svc_cfg[i].pipe_dir;
		req->svc_cfg[i].pipe_num = config->ce_svc_cfg[i].pipe_num;
	}

	req->shadow_reg_valid = 1;
	req->shadow_reg_len = config->shadow_reg_cfg ?
		min_t(u32, config->num_shadow_reg_cfg, WLFW_MAX_NUM_SHADOW_REG) : 0;
	if (req->shadow_reg_len)
		memcpy(req->shadow_reg, config->shadow_reg_cfg,
		       sizeof(req->shadow_reg[0]) * req->shadow_reg_len);

	ret = wlfw_wlan_cfg_send_sync_msg(priv, req);
	kfree(req);
	if (ret)
		goto out;

send_mode:
	ret = wlfw_wlan_mode_send_sync_msg(priv,
					   (enum wlfw_driver_mode_enum_v01)mode);
out:
	return test_bit(SKIP_QMI, &quirks) ? 0 : ret;
}

int icnss_send_wlan_disable_to_fw(struct icnss_priv *priv)
{
	return wlfw_wlan_mode_send_sync_msg(priv, QMI_WLFW_OFF_V01);
}
