// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM8150 modem diagnostic heap, based on the Qualcomm DHMS v01 service.
 * Copyright (c) 2013-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>

#define MEMSHARE_SERVICE	0x34
#define MEMSHARE_ALLOC		0x22
#define MEMSHARE_FREE		0x23
#define MEMSHARE_QUERY		0x24
#define MEMSHARE_MAX_MSG	255
#define MEMSHARE_MPSS		0
#define MEMSHARE_DIAG		1
#define MEMSHARE_ALIGN_4K	11

struct memshare_block {
	u64 addr;
	u32 size;
};

struct memshare {
	struct qmi_handle qmi;
	struct device *dev;
	struct memshare_block block;
	u64 owners;
};

struct memshare_req {
	u32 client;
	u32 proc;
	u32 sequence;
	u32 size;
	u32 alignment;
	u32 count;
	struct memshare_block block;
	u8 client_valid;
	u8 proc_valid;
	u8 sequence_valid;
};

struct memshare_resp {
	struct qmi_response_type_v01 status;
	u8 value_valid;
	u32 value;	/* Query size or allocation sequence number */
	u8 block_valid;
	u32 count;
	struct memshare_block block;
};

#define MEMSHARE_FIELD(type, tag, kind, width, member) \
	{ .data_type = kind, .tlv_type = tag, .elem_len = 1, \
	  .elem_size = sizeof(width), \
	  .offset = offsetof(struct type, member) }

static const struct qmi_elem_info memshare_block_ei[] = {
	MEMSHARE_FIELD(memshare_block, 0, QMI_UNSIGNED_8_BYTE, u64, addr),
	MEMSHARE_FIELD(memshare_block, 0, QMI_UNSIGNED_4_BYTE, u32, size),
	{}
};

/* DHMS encodes a one-byte count that the QMI helpers store as a u32. */
#define MEMSHARE_COUNT(type, tag) \
	{ .data_type = QMI_DATA_LEN, .tlv_type = tag, .elem_len = 1, \
	  .elem_size = sizeof(u8), .offset = offsetof(struct type, count) }

#define MEMSHARE_BLOCK(type, tag) \
	{ .data_type = QMI_STRUCT, .tlv_type = tag, .elem_len = 1, \
	  .elem_size = sizeof(struct memshare_block), .array_type = VAR_LEN_ARRAY, \
	  .offset = offsetof(struct type, block), .ei_array = memshare_block_ei }

static const struct qmi_elem_info memshare_query_ei[] = {
	MEMSHARE_FIELD(memshare_req, 0x01, QMI_OPT_FLAG, u8, client_valid),
	MEMSHARE_FIELD(memshare_req, 0x01, QMI_UNSIGNED_4_BYTE, u32, client),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_UNSIGNED_4_BYTE, u32, proc),
	{}
};

static const struct qmi_elem_info memshare_alloc_ei[] = {
	MEMSHARE_FIELD(memshare_req, 0x01, QMI_UNSIGNED_4_BYTE, u32, size),
	MEMSHARE_FIELD(memshare_req, 0x02, QMI_UNSIGNED_4_BYTE, u32, client),
	MEMSHARE_FIELD(memshare_req, 0x03, QMI_OPT_FLAG, u8, proc_valid),
	MEMSHARE_FIELD(memshare_req, 0x03, QMI_UNSIGNED_4_BYTE, u32, proc),
	MEMSHARE_FIELD(memshare_req, 0x04, QMI_OPT_FLAG, u8, sequence_valid),
	MEMSHARE_FIELD(memshare_req, 0x04, QMI_UNSIGNED_4_BYTE, u32, sequence),
	MEMSHARE_FIELD(memshare_req, 0x11, QMI_UNSIGNED_4_BYTE, u32, alignment),
	{}
};

static const struct qmi_elem_info memshare_free_ei[] = {
	MEMSHARE_COUNT(memshare_req, 0x01),
	MEMSHARE_BLOCK(memshare_req, 0x01),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_OPT_FLAG, u8, client_valid),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_UNSIGNED_4_BYTE, u32, client),
	MEMSHARE_FIELD(memshare_req, 0x11, QMI_UNSIGNED_4_BYTE, u32, proc),
	{}
};

static const struct qmi_elem_info memshare_resp_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct qmi_response_type_v01),
		.tlv_type = 0x02,
		.offset = offsetof(struct memshare_resp, status),
		.ei_array = qmi_response_type_v01_ei,
	},
	MEMSHARE_FIELD(memshare_resp, 0x10, QMI_OPT_FLAG, u8, value_valid),
	MEMSHARE_FIELD(memshare_resp, 0x10, QMI_UNSIGNED_4_BYTE, u32, value),
	MEMSHARE_FIELD(memshare_resp, 0x11, QMI_OPT_FLAG, u8, block_valid),
	MEMSHARE_COUNT(memshare_resp, 0x11),
	MEMSHARE_BLOCK(memshare_resp, 0x11),
	{}
};

static void memshare_reply(struct memshare *ms, struct sockaddr_qrtr *sq,
			   struct qmi_txn *txn, u16 msg, struct memshare_resp *resp)
{
	ssize_t ret;

	/* Only the modem at QRTR node zero may discover its physical heap. */
	if (sq->sq_node != MEMSHARE_MPSS || sq->sq_node == ms->qmi.sq.sq_node)
		return;

	if (resp->status.error)
		resp->status.result = QMI_RESULT_FAILURE_V01;

	ret = qmi_send_response(&ms->qmi, sq, txn, msg, MEMSHARE_MAX_MSG,
				memshare_resp_ei, resp);
	if (ret < 0)
		dev_err_ratelimited(ms->dev, "QMI response %#x failed: %zd\n", msg, ret);
	else if (resp->block_valid)
		dev_notice_once(ms->dev, "sent %u-byte diagnostic heap reply to modem\n",
				ms->block.size);
}

static void memshare_query(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			   struct qmi_txn *txn, const void *decoded)
{
	struct memshare *ms = container_of(qmi, struct memshare, qmi);
	const struct memshare_req *req = decoded;
	struct memshare_resp resp = {};

	if (!req->client_valid || req->proc != MEMSHARE_MPSS) {
		resp.status.error = QMI_ERR_INVALID_ID_V01;
	} else {
		/* The GPS and FTM clients have no guaranteed heap on SM8150. */
		resp.value_valid = 1;
		if (req->client == MEMSHARE_DIAG)
			resp.value = ms->block.size;
	}

	memshare_reply(ms, sq, txn, MEMSHARE_QUERY, &resp);
}

static void memshare_alloc(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			   struct qmi_txn *txn, const void *decoded)
{
	struct memshare *ms = container_of(qmi, struct memshare, qmi);
	const struct memshare_req *req = decoded;
	struct memshare_resp resp = {};

	if (!req->proc_valid || !req->sequence_valid || !req->size) {
		resp.status.error = QMI_ERR_MALFORMED_MSG_V01;
	} else if (req->client != MEMSHARE_DIAG || req->proc != MEMSHARE_MPSS) {
		resp.status.error = QMI_ERR_INVALID_ID_V01;
	} else if (req->size > ms->block.size || req->alignment > MEMSHARE_ALIGN_4K) {
		resp.status.error = QMI_ERR_NO_MEMORY_V01;
	} else {
		resp.value_valid = 1;
		resp.value = req->sequence;
		resp.block_valid = 1;
		resp.count = 1;
		resp.block = ms->block;
	}

	memshare_reply(ms, sq, txn, MEMSHARE_ALLOC, &resp);
}

static void memshare_free(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			  struct qmi_txn *txn, const void *decoded)
{
	struct memshare *ms = container_of(qmi, struct memshare, qmi);
	const struct memshare_req *req = decoded;
	struct memshare_resp resp = {};

	/* A guaranteed heap remains assigned across frees and modem restarts. */
	if (req->proc != MEMSHARE_MPSS ||
	    (req->client_valid && req->client != MEMSHARE_DIAG) ||
	    req->count != 1 || req->block.addr != ms->block.addr ||
	    req->block.size != ms->block.size)
		resp.status.error = QMI_ERR_INVALID_ID_V01;

	memshare_reply(ms, sq, txn, MEMSHARE_FREE, &resp);
}

static const struct qmi_msg_handler memshare_handlers[] = {
	{
		.type = QMI_REQUEST,
		.msg_id = MEMSHARE_QUERY,
		.ei = memshare_query_ei,
		.decoded_size = sizeof(struct memshare_req),
		.fn = memshare_query,
	}, {
		.type = QMI_REQUEST,
		.msg_id = MEMSHARE_ALLOC,
		.ei = memshare_alloc_ei,
		.decoded_size = sizeof(struct memshare_req),
		.fn = memshare_alloc,
	}, {
		.type = QMI_REQUEST,
		.msg_id = MEMSHARE_FREE,
		.ei = memshare_free_ei,
		.decoded_size = sizeof(struct memshare_req),
		.fn = memshare_free,
	},
	{}
};

static int memshare_assign(struct memshare *ms, u32 vmid)
{
	const struct qcom_scm_vmperm perm = {
		.vmid = vmid,
		.perm = QCOM_SCM_PERM_RW,
	};
	int ret;

	ret = qcom_scm_assign_mem(ms->block.addr, ms->block.size, &ms->owners, &perm, 1);
	return ret > 0 ? -EIO : ret;
}

static void memshare_reclaim(void *data)
{
	struct memshare *ms = data;
	int ret;

	ret = memshare_assign(ms, QCOM_SCM_VMID_HLOS);
	if (ret)
		dev_err(ms->dev, "failed to reclaim diagnostic heap: %d\n", ret);
}

static int memshare_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reserved_mem *rmem;
	struct memshare *ms;
	void __iomem *base;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	rmem = of_reserved_mem_lookup(dev->of_node);
	if (!rmem || !rmem->size || rmem->size > U32_MAX ||
	    rmem->base > U32_MAX - (rmem->size - 1) ||
	    !PAGE_ALIGNED(rmem->base) || !PAGE_ALIGNED(rmem->size) ||
	    !of_property_read_bool(dev->of_node, "no-map") ||
	    of_property_read_bool(dev->of_node, "reusable"))
		return dev_err_probe(dev, -EINVAL, "invalid diagnostic heap\n");

	ms = devm_kzalloc(dev, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;

	ms->dev = dev;
	ms->owners = BIT_ULL(QCOM_SCM_VMID_HLOS);
	ms->block.addr = rmem->base;
	ms->block.size = rmem->size;

	base = ioremap_wc(rmem->base, rmem->size);
	if (!base)
		return -ENOMEM;
	memset_io(base, 0, rmem->size);
	/* Finish clearing the carveout before transferring ownership. */
	wmb();
	iounmap(base);

	ret = memshare_assign(ms, QCOM_SCM_VMID_MSS_MSA);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assign diagnostic heap\n");

	ret = devm_add_action_or_reset(dev, memshare_reclaim, ms);
	if (ret)
		return ret;

	ret = qmi_handle_init(&ms->qmi, MEMSHARE_MAX_MSG, NULL, memshare_handlers);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize QMI handle\n");

	platform_set_drvdata(pdev, ms);
	ret = qmi_add_server(&ms->qmi, MEMSHARE_SERVICE, 1, 1);
	if (ret) {
		qmi_handle_release(&ms->qmi);
		return dev_err_probe(dev, ret, "failed to register QMI service\n");
	}

	return 0;
}

static void memshare_remove(struct platform_device *pdev)
{
	struct memshare *ms = platform_get_drvdata(pdev);

	qmi_handle_release(&ms->qmi);
}

static const struct of_device_id memshare_match[] = {
	{ .compatible = "qcom,sm8150-memshare" },
	{}
};

static struct platform_driver memshare_driver = {
	.driver = {
		.name = "qcom-memshare",
		.of_match_table = memshare_match,
		.suppress_bind_attrs = true,
	},
	.probe = memshare_probe,
	.remove = memshare_remove,
};
builtin_platform_driver(memshare_driver);
