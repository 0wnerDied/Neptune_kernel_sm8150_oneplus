/* SPDX-License-Identifier: GPL-2.0 */

/* Copyright (c) 2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2018-2024 Linaro Ltd.
 */
#ifndef _IPA_QMI_H_
#define _IPA_QMI_H_

#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <linux/soc/qcom/qmi.h>

#include <uapi/linux/qcom-ipa-ipacm.h>

struct ipa;
struct ipa_qmi_ipacm;
struct ipa_qmi_ipacm_rules;

/* Signed Android IPA_IOCTL_QUERY_INTF_EXT_PROPS array entry. */
struct ipa_ipacm_ext_prop {
	u32 ip;
	struct ipa_ipacm_rule_eq eq;
	u32 action;
	u32 route_index;
	u8 mux_id;
	u32 filter_handle;
	u8 xlat;
	u32 rule_id;
	u8 hashable;
	u8 replicate;
};

/**
 * struct ipa_qmi - QMI state associated with an IPA
 * @client_handle:	Used to send an QMI requests to the modem
 * @server_handle:	Used to handle QMI requests from the modem
 * @modem_lock:	Protects the modem address and client work scheduling
 * @modem_sq:		Socket address for the modem QMI server
 * @init_driver_work:	Work structure used for INIT_DRIVER message handling
 * @ipacm:		OnePlus SM8150 WAN ioctl lifetime
 * @rules:		Published modem filter rules
 * @stopping:		True after client work scheduling has been disabled
 * @indication_lock:	Serializes client registration and INIT_COMPLETE
 * @indication_sq:	Socket address of the modem QMI subscriber
 * @initial_boot:	True if first boot has not yet completed
 * @uc_ready:		True once DRIVER_INIT_COMPLETE request received
 * @modem_ready:	True when INIT_DRIVER response received
 * @indication_sent:	True when INIT_COMPLETE indication sent
 */
struct ipa_qmi {
	struct qmi_handle client_handle;
	struct qmi_handle server_handle;

	/* Information used for the client handle */
	spinlock_t modem_lock;
	struct sockaddr_qrtr modem_sq;
	struct work_struct init_driver_work;
	struct ipa_qmi_ipacm *ipacm;
	struct ipa_qmi_ipacm_rules __rcu *rules;
	bool stopping;

	/* Flags used in negotiating readiness */
	struct mutex indication_lock;
	struct sockaddr_qrtr indication_sq;
	bool initial_boot;
	bool uc_ready;
	bool modem_ready;
	bool indication_sent;
};

/**
 * ipa_qmi_setup() - Set up for QMI message exchange
 * @ipa:		IPA pointer
 *
 * This is called at the end of ipa_setup(), to prepare for the exchange
 * of QMI messages that perform a "handshake" between the AP and modem.
 * When the modem QMI server announces its presence, an AP request message
 * supplies operating parameters to be used to the modem, and the modem
 * acknowledges receipt of those parameters.  The modem will not touch the
 * IPA hardware until this handshake is complete.
 *
 * If the modem crashes (or shuts down) a new handshake begins when the
 * modem's QMI server is started again.
 */
int ipa_qmi_setup(struct ipa *ipa);
u32 ipa_qmi_ipacm_ext_count(struct ipa *ipa);
int ipa_qmi_ipacm_query_ext(struct ipa *ipa, void __user *arg, u8 mux_id);
void ipa_qmi_ipacm_stop(struct ipa *ipa);
int ipa_qmi_wdi2_force_clear(struct ipa *ipa, u32 endpoint, bool enable);

/**
 * ipa_qmi_teardown() - Tear down IPA QMI handles
 * @ipa:		IPA pointer
 */
void ipa_qmi_teardown(struct ipa *ipa);

#endif /* !_IPA_QMI_H_ */
