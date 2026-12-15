/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2017-2019, The Linux Foundation. All rights reserved.
 */

#ifndef __ICNSS_QMI_H__
#define __ICNSS_QMI_H__

#include <linux/types.h>
#include <soc/qcom/icnss.h>

struct icnss_event_server_arrive_data;
struct icnss_priv;

int wlfw_ind_register_send_sync_msg(struct icnss_priv *priv, bool *fw_ready);
int icnss_connect_to_fw_server(struct icnss_priv *priv,
			       const struct icnss_event_server_arrive_data *data);
int wlfw_msa_mem_info_send_sync_msg(struct icnss_priv *priv);
int wlfw_msa_ready_send_sync_msg(struct icnss_priv *priv);
int wlfw_cap_send_sync_msg(struct icnss_priv *priv);
int wlfw_dynamic_feature_mask_send_sync_msg(struct icnss_priv *priv, u64 mask);
int icnss_clear_server(struct icnss_priv *priv);
int wlfw_rejuvenate_ack_send_sync_msg(struct icnss_priv *priv);
int wlfw_send_modem_shutdown_msg(struct icnss_priv *priv);
int wlfw_ini_send_sync_msg(struct icnss_priv *priv, u8 fw_log_mode);
int wlfw_athdiag_read_send_sync_msg(struct icnss_priv *priv, u32 offset,
				    u32 mem_type, u32 data_len, u8 *data);
int wlfw_athdiag_write_send_sync_msg(struct icnss_priv *priv, u32 offset,
				     u32 mem_type, u32 data_len,
				     const u8 *data);
int icnss_send_wlan_enable_to_fw(struct icnss_priv *priv,
				 struct icnss_wlan_enable_cfg *config,
				 enum icnss_driver_mode mode,
				 const char *host_version);
int icnss_send_wlan_disable_to_fw(struct icnss_priv *priv);
int icnss_register_fw_service(struct icnss_priv *priv);
void icnss_unregister_fw_service(struct icnss_priv *priv);

#endif /* __ICNSS_QMI_H__ */
