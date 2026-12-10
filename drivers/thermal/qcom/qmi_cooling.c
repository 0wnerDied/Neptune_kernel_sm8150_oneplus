// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2021, The Linux Foundation. All rights reserved.
 *
 * Qualcomm QMI Thermal Mitigation Device service, version 1.
 */

#include <linux/module.h>
#include <linux/net.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/thermal.h>

#define TMD_SERVICE_ID		0x18
#define TMD_SERVICE_VERSION	1
#define TMD_GET_DEVICE_LIST	0x20
#define TMD_SET_LEVEL		0x21
#define TMD_NAME_MAX		32
#define TMD_LIST_MAX		32
#define TMD_LIST_RESP_LEN	1099
#define TMD_SET_REQ_LEN		40
#define TMD_RETRIES		3
#define TMD_TIMEOUT		msecs_to_jiffies(100)

struct tmd_id {
	char name[TMD_NAME_MAX + 1];
};

struct tmd_level {
	struct tmd_id id;
	u8 level;
};

struct tmd_list_resp {
	struct qmi_response_type_v01 resp;
	u8 valid;
	u32 count;
	struct tmd_level devices[TMD_LIST_MAX];
};

static const struct qmi_elem_info tmd_id_ei[] = {
	{
		.data_type = QMI_STRING,
		.elem_len = TMD_NAME_MAX + 1,
		.elem_size = sizeof(char),
		.offset = offsetof(struct tmd_id, name),
	},
	{ .data_type = QMI_EOTI }
};

static const struct qmi_elem_info tmd_level_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct tmd_id),
		.offset = offsetof(struct tmd_level, id),
		.ei_array = tmd_id_ei,
	}, {
		.data_type = QMI_UNSIGNED_1_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.offset = offsetof(struct tmd_level, level),
	},
	{ .data_type = QMI_EOTI }
};

static const struct qmi_elem_info tmd_list_resp_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct qmi_response_type_v01),
		.tlv_type = 0x02,
		.offset = offsetof(struct tmd_list_resp, resp),
		.ei_array = qmi_response_type_v01_ei,
	}, {
		.data_type = QMI_OPT_FLAG,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x10,
		.offset = offsetof(struct tmd_list_resp, valid),
	}, {
		.data_type = QMI_DATA_LEN,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x10,
		.offset = offsetof(struct tmd_list_resp, count),
	}, {
		.data_type = QMI_STRUCT,
		.elem_len = TMD_LIST_MAX,
		.elem_size = sizeof(struct tmd_level),
		.array_type = VAR_LEN_ARRAY,
		.tlv_type = 0x10,
		.offset = offsetof(struct tmd_list_resp, devices),
		.ei_array = tmd_level_ei,
	},
	{ .data_type = QMI_EOTI }
};

static const struct qmi_elem_info tmd_set_req_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct tmd_id),
		.tlv_type = 0x01,
		.offset = offsetof(struct tmd_level, id),
		.ei_array = tmd_id_ei,
	}, {
		.data_type = QMI_UNSIGNED_1_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x02,
		.offset = offsetof(struct tmd_level, level),
	},
	{ .data_type = QMI_EOTI }
};

static const struct qmi_elem_info tmd_set_resp_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct qmi_response_type_v01),
		.tlv_type = 0x02,
		.ei_array = qmi_response_type_v01_ei,
	},
	{ .data_type = QMI_EOTI }
};

struct tmd_cooler {
	struct tmd_instance *tmd;
	struct device_node *np;
	struct thermal_cooling_device *cdev;
	struct tmd_level request;
	u8 max_level;
	bool online;
	bool pending;
};

struct tmd_instance {
	struct device *dev;
	struct qmi_handle qmi;
	struct sockaddr_qrtr server;
	struct delayed_work discover;
	/* QMI receive callbacks must never wait for a synchronous request. */
	struct mutex lock;
	struct mutex tx_lock;
	u32 generation;
	u32 retries;
	u32 count;
	struct tmd_cooler coolers[] __counted_by(count);
};

static int tmd_request(struct tmd_instance *tmd, struct sockaddr_qrtr *server,
		       unsigned int id, size_t len, const struct qmi_elem_info *req_ei,
		       const void *req, const struct qmi_elem_info *resp_ei,
		       void *resp, struct qmi_response_type_v01 *status)
{
	struct qmi_txn txn;
	int ret;

	status->result = QMI_RESULT_FAILURE_V01;
	ret = qmi_txn_init(&tmd->qmi, &txn, resp_ei, resp);
	if (ret < 0)
		return ret;

	ret = qmi_send_request(&tmd->qmi, server, &txn, id, len, req_ei, req);
	if (ret < 0) {
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, TMD_TIMEOUT);
	if (ret < 0)
		return ret;

	return status->result == QMI_RESULT_SUCCESS_V01 ? 0 : -EREMOTEIO;
}

static int tmd_send_level(struct tmd_cooler *cooler, struct sockaddr_qrtr *server)
{
	struct tmd_instance *tmd = cooler->tmd;
	struct qmi_response_type_v01 resp = {};
	int ret;

	lockdep_assert_held(&tmd->tx_lock);
	ret = tmd_request(tmd, server, TMD_SET_LEVEL, TMD_SET_REQ_LEN,
			  tmd_set_req_ei, &cooler->request, tmd_set_resp_ei,
			  &resp, &resp);
	cooler->pending = ret != 0;
	if (ret)
		dev_err_ratelimited(tmd->dev, "%pOF: level %u failed: %d (QMI %u)\n",
				    cooler->np, cooler->request.level, ret, resp.error);
	return ret;
}

static int tmd_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct tmd_cooler *cooler = cdev->devdata;

	guard(mutex)(&cooler->tmd->lock);
	*state = cooler->max_level;
	return 0;
}

static int tmd_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct tmd_cooler *cooler = cdev->devdata;

	guard(mutex)(&cooler->tmd->lock);
	*state = cooler->request.level;
	return 0;
}

static int tmd_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct tmd_cooler *cooler = cdev->devdata;
	struct tmd_instance *tmd = cooler->tmd;
	struct sockaddr_qrtr server;

	guard(mutex)(&tmd->tx_lock);
	scoped_guard(mutex, &tmd->lock) {
		if (state > cooler->max_level)
			return -EINVAL;

		if (state == cooler->request.level && !cooler->pending)
			return 0;
		cooler->request.level = state;
		if (!cooler->online)
			return 0;
		server = tmd->server;
	}

	int ret = tmd_send_level(cooler, &server);

	if (ret)
		queue_delayed_work(system_dfl_wq, &tmd->discover, HZ);
	return ret;
}

static const struct thermal_cooling_device_ops tmd_ops = {
	.get_max_state = tmd_get_max_state,
	.get_cur_state = tmd_get_cur_state,
	.set_cur_state = tmd_set_cur_state,
};

static int tmd_activate(struct tmd_cooler *cooler, u32 generation, u8 max_level)
{
	struct tmd_instance *tmd = cooler->tmd;
	struct thermal_cooling_device *cdev;
	struct sockaddr_qrtr server;
	bool changed;
	int ret;

	scoped_guard(mutex, &tmd->tx_lock) {
		scoped_guard(mutex, &tmd->lock) {
			if (generation != tmd->generation)
				return -ENOTCONN;

			if (cooler->online && !cooler->pending && cooler->cdev)
				return 0;
			server = tmd->server;
			changed = cooler->max_level != max_level;
			cooler->max_level = max_level;
			cooler->request.level = min(cooler->request.level, max_level);
			cooler->online = true;
		}
		ret = tmd_send_level(cooler, &server);
	}

	/* Registration can call back into the cooling ops immediately. */
	if (!cooler->cdev) {
		cdev = thermal_of_cooling_device_register(cooler->np, 0, cooler->np->name,
							  cooler, &tmd_ops);
		if (IS_ERR(cdev))
			return PTR_ERR(cdev);
		cooler->cdev = cdev;
	} else if (changed) {
		thermal_cooling_device_update(cooler->cdev);
	}

	return ret;
}

static void tmd_discover(struct work_struct *work)
{
	struct tmd_instance *tmd = container_of(to_delayed_work(work),
						struct tmd_instance, discover);
	struct sockaddr_qrtr server;
	u32 generation;
	int ret, error = 0;

	scoped_guard(mutex, &tmd->lock) {
		if (!tmd->server.sq_family)
			return;
		server = tmd->server;
		generation = tmd->generation;
	}

	struct tmd_list_resp *list __free(kfree) = kzalloc_obj(*list);
	if (!list) {
		ret = -ENOMEM;
		goto retry;
	}

	ret = tmd_request(tmd, &server, TMD_GET_DEVICE_LIST, 0, NULL, NULL,
			  tmd_list_resp_ei, list, &list->resp);
	if (ret)
		goto retry;
	if (!list->valid || list->count > ARRAY_SIZE(list->devices)) {
		dev_err(tmd->dev, "invalid TMD list from %u:%u\n",
			server.sq_node, server.sq_port);
		return;
	}

	for (u32 i = 0; i < tmd->count; i++) {
		struct tmd_cooler *cooler = &tmd->coolers[i];

		for (u32 j = 0; j < list->count; j++) {
			struct tmd_level *entry = &list->devices[j];

			if (strcasecmp(entry->id.name, cooler->request.id.name))
				continue;

			ret = tmd_activate(cooler, generation, entry->level);
			if (ret)
				error = ret;
			break;
		}
	}
	ret = error;

retry:
	scoped_guard(mutex, &tmd->lock) {
		if (generation != tmd->generation)
			return;
		if (!ret) {
			tmd->retries = 0;
			return;
		}
		dev_err_ratelimited(tmd->dev, "TMD discovery on %u:%u failed: %d\n",
				    server.sq_node, server.sq_port, ret);
		if (tmd->retries < TMD_RETRIES)
			queue_delayed_work(system_dfl_wq, &tmd->discover, HZ << tmd->retries++);
	}
}

static void tmd_disconnect(struct tmd_instance *tmd)
{
	lockdep_assert_held(&tmd->lock);
	tmd->generation++;
	tmd->retries = 0;
	tmd->server.sq_family = 0;
	for (u32 i = 0; i < tmd->count; i++)
		tmd->coolers[i].online = false;
}

static int tmd_new_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct tmd_instance *tmd = container_of(qmi, struct tmd_instance, qmi);

	guard(mutex)(&tmd->lock);
	tmd_disconnect(tmd);
	tmd->server.sq_family = AF_QIPCRTR;
	tmd->server.sq_node = svc->node;
	tmd->server.sq_port = svc->port;
	mod_delayed_work(system_dfl_wq, &tmd->discover, 0);
	return 0;
}

static void tmd_del_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct tmd_instance *tmd = container_of(qmi, struct tmd_instance, qmi);

	guard(mutex)(&tmd->lock);
	if (tmd->server.sq_node == svc->node && tmd->server.sq_port == svc->port)
		tmd_disconnect(tmd);
}

static const struct qmi_ops tmd_qmi_ops = {
	.new_server = tmd_new_server,
	.del_server = tmd_del_server,
};

static void tmd_release(void *data)
{
	struct tmd_instance *tmd = data;

	disable_delayed_work_sync(&tmd->discover);
	for (u32 i = 0; i < tmd->count; i++) {
		thermal_cooling_device_unregister(tmd->coolers[i].cdev);
		of_node_put(tmd->coolers[i].np);
	}
	qmi_handle_release(&tmd->qmi);
}

static int tmd_add_instance(struct device *dev, struct device_node *np)
{
	struct tmd_instance *tmd;
	u32 instance, count, i = 0;
	int ret;

	count = of_get_available_child_count(np);
	if (!count || count > TMD_LIST_MAX)
		return -EINVAL;
	ret = of_property_read_u32(np, "qcom,instance-id", &instance);
	if (ret || instance > 0xffffff)
		return -EINVAL;

	tmd = devm_kzalloc(dev, struct_size(tmd, coolers, count), GFP_KERNEL);
	if (!tmd)
		return -ENOMEM;
	tmd->dev = dev;
	tmd->count = count;
	mutex_init(&tmd->lock);
	mutex_init(&tmd->tx_lock);
	INIT_DELAYED_WORK(&tmd->discover, tmd_discover);

	ret = qmi_handle_init(&tmd->qmi, TMD_LIST_RESP_LEN, &tmd_qmi_ops, NULL);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, tmd_release, tmd);
	if (ret)
		return ret;

	for_each_available_child_of_node_scoped(np, child) {
		struct tmd_cooler *cooler;
		const char *name;

		if (i >= count)
			return -EINVAL;
		cooler = &tmd->coolers[i++];
		ret = of_property_read_string(child, "qcom,qmi-dev-name", &name);
		if (ret || !*name || strscpy(cooler->request.id.name, name) < 0)
			return -EINVAL;
		cooler->np = of_node_get(child);
		cooler->tmd = tmd;
	}

	if (i != count)
		return -EINVAL;
	return qmi_add_lookup(&tmd->qmi, TMD_SERVICE_ID, TMD_SERVICE_VERSION, instance);
}

static int tmd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret = -EINVAL;

	for_each_available_child_of_node_scoped(dev->of_node, np) {
		ret = tmd_add_instance(dev, np);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set up %pOF\n", np);
	}
	return ret;
}

static const struct of_device_id tmd_match[] = {
	{ .compatible = "qcom,qmi-cooling-devices" },
	{}
};
MODULE_DEVICE_TABLE(of, tmd_match);

static struct platform_driver tmd_driver = {
	.probe = tmd_probe,
	.driver = {
		.name = "qmi-cooling-device",
		.of_match_table = tmd_match,
	},
};
module_platform_driver(tmd_driver);

MODULE_DESCRIPTION("Qualcomm QMI thermal mitigation devices");
MODULE_LICENSE("GPL");
