// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM8150 modem dynamic heap sharing, based on the Qualcomm DHMS v01 service.
 * Copyright (c) 2013-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>

#define MEMSHARE_SERVICE		0x34
#define MEMSHARE_ALLOC			0x22
#define MEMSHARE_FREE			0x23
#define MEMSHARE_QUERY			0x24
#define MEMSHARE_MAX_MSG		255
#define MEMSHARE_MPSS			0
#define MEMSHARE_GPS			0
#define MEMSHARE_DIAG			1
#define MEMSHARE_FTM			2
#define MEMSHARE_MAX_CLIENTS		3
#define MEMSHARE_MAX_BLOCKS		16
#define MEMSHARE_ALIGN_4K		11
#define MEMSHARE_MAX_ALIGN_1M		19
#define MEMSHARE_MAX_DYNAMIC_SIZE	SZ_16M

struct memshare_block {
	u64 addr;
	u32 size;
};

struct memshare_client {
	void *vaddr;
	dma_addr_t dma_addr;
	size_t alloc_size;
	u32 req_size;
	u64 owners;
	bool allotted;
};

struct memshare {
	struct qmi_handle qmi;
	struct device *dev;
	struct mutex lock; /* Serializes client heap allocations and frees. */
	struct memshare_block diag;
	u64 diag_owners;
	struct memshare_client clients[MEMSHARE_MAX_CLIENTS];
};

struct memshare_req {
	u32 client;
	u32 proc;
	u32 sequence;
	u32 size;
	u8 alloc_contiguous_valid;
	u8 alloc_contiguous;
	u8 alignment_valid;
	u32 alignment;
	u32 count;
	struct memshare_block blocks[MEMSHARE_MAX_BLOCKS];
	u8 client_valid;
	u8 proc_valid;
};

struct memshare_resp {
	struct qmi_response_type_v01 status;
	u8 value_valid;
	u32 value;	/* Query size or allocation sequence number */
	u8 block_valid;
	u32 count;
	struct memshare_block blocks[MEMSHARE_MAX_BLOCKS];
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
	{ .data_type = QMI_STRUCT, .tlv_type = tag, \
	  .elem_len = MEMSHARE_MAX_BLOCKS, \
	  .elem_size = sizeof(struct memshare_block), \
	  .array_type = VAR_LEN_ARRAY, \
	  .offset = offsetof(struct type, blocks), \
	  .ei_array = memshare_block_ei }

static const struct qmi_elem_info memshare_query_ei[] = {
	MEMSHARE_FIELD(memshare_req, 0x01, QMI_UNSIGNED_4_BYTE, u32, client),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_OPT_FLAG, u8, proc_valid),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_UNSIGNED_4_BYTE, u32, proc),
	{}
};

static const struct qmi_elem_info memshare_alloc_ei[] = {
	MEMSHARE_FIELD(memshare_req, 0x01, QMI_UNSIGNED_4_BYTE, u32, size),
	MEMSHARE_FIELD(memshare_req, 0x02, QMI_UNSIGNED_4_BYTE, u32, client),
	MEMSHARE_FIELD(memshare_req, 0x03, QMI_UNSIGNED_4_BYTE, u32, proc),
	MEMSHARE_FIELD(memshare_req, 0x04, QMI_UNSIGNED_4_BYTE, u32, sequence),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_OPT_FLAG, u8, alloc_contiguous_valid),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_UNSIGNED_1_BYTE, u8, alloc_contiguous),
	MEMSHARE_FIELD(memshare_req, 0x11, QMI_OPT_FLAG, u8, alignment_valid),
	MEMSHARE_FIELD(memshare_req, 0x11, QMI_UNSIGNED_4_BYTE, u32, alignment),
	{}
};

static const struct qmi_elem_info memshare_free_ei[] = {
	MEMSHARE_COUNT(memshare_req, 0x01),
	MEMSHARE_BLOCK(memshare_req, 0x01),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_OPT_FLAG, u8, client_valid),
	MEMSHARE_FIELD(memshare_req, 0x10, QMI_UNSIGNED_4_BYTE, u32, client),
	MEMSHARE_FIELD(memshare_req, 0x11, QMI_OPT_FLAG, u8, proc_valid),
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

static int memshare_assign_range(phys_addr_t addr, size_t size, u64 *owners,
				 u32 vmid, int perms)
{
	const struct qcom_scm_vmperm perm = {
		.vmid = vmid,
		.perm = perms,
	};
	int ret;

	ret = qcom_scm_assign_mem(addr, size, owners, &perm, 1);
	return ret > 0 ? -EIO : ret;
}

static int memshare_release_dynamic(struct memshare *ms, u32 client_id)
{
	struct memshare_client *client = &ms->clients[client_id];
	int ret;

	if (!client->allotted)
		return 0;

	ret = memshare_assign_range(client->dma_addr, client->alloc_size,
				    &client->owners, QCOM_SCM_VMID_HLOS,
				    QCOM_SCM_PERM_RWX);
	if (ret) {
		dev_err(ms->dev,
			"failed to reclaim client %u heap %pad (%zu bytes): %d\n",
			client_id, &client->dma_addr, client->alloc_size, ret);
		return ret;
	}

	dma_free_attrs(ms->dev, client->alloc_size, client->vaddr,
		       client->dma_addr, DMA_ATTR_NO_KERNEL_MAPPING);
	memset(client, 0, sizeof(*client));
	return 0;
}

static size_t memshare_align_bytes(const struct memshare_req *req)
{
	if (!req->alignment_valid || req->alignment <= MEMSHARE_ALIGN_4K)
		return PAGE_SIZE;
	if (req->alignment > MEMSHARE_MAX_ALIGN_1M)
		return SZ_1M;
	return BIT_ULL(req->alignment + 1);
}

static int memshare_alloc_dynamic(struct memshare *ms, u32 client_id,
				  const struct memshare_req *req,
				  struct memshare_block *out)
{
	struct memshare_client *client = &ms->clients[client_id];
	size_t align = memshare_align_bytes(req);
	size_t alloc_size;
	dma_addr_t dma_addr;
	void *vaddr;
	u64 owners;
	int ret;

	if (req->size > MEMSHARE_MAX_DYNAMIC_SIZE)
		return -ENOMEM;

	alloc_size = max_t(size_t, PAGE_ALIGN(req->size), align);

	if (client->allotted) {
		if (alloc_size <= client->alloc_size &&
		    IS_ALIGNED(client->dma_addr, align)) {
			client->req_size = req->size;
			out->addr = client->dma_addr;
			out->size = client->req_size;
			return 0;
		}
		ret = memshare_release_dynamic(ms, client_id);
		if (ret)
			return ret;
	}

	vaddr = dma_alloc_attrs(ms->dev, alloc_size, &dma_addr, GFP_KERNEL,
				DMA_ATTR_NO_KERNEL_MAPPING);
	if (!vaddr)
		return -ENOMEM;

	owners = BIT_ULL(QCOM_SCM_VMID_HLOS);
	ret = memshare_assign_range(dma_addr, alloc_size, &owners,
				    QCOM_SCM_VMID_MSS_MSA, QCOM_SCM_PERM_RW);
	if (ret) {
		dev_err(ms->dev,
			"failed to assign client %u heap %pad (%zu bytes): %d\n",
			client_id, &dma_addr, alloc_size, ret);
		dma_free_attrs(ms->dev, alloc_size, vaddr, dma_addr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
		return ret;
	}

	client->vaddr = vaddr;
	client->dma_addr = dma_addr;
	client->alloc_size = alloc_size;
	client->req_size = req->size;
	client->owners = owners;
	client->allotted = true;

	out->addr = dma_addr;
	out->size = req->size;
	dev_info(ms->dev, "allocated %u bytes (%zu mapped) at %pad for client %u\n",
		 req->size, alloc_size, &dma_addr, client_id);
	return 0;
}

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
}

static void memshare_query(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			   struct qmi_txn *txn, const void *decoded)
{
	struct memshare *ms = container_of(qmi, struct memshare, qmi);
	const struct memshare_req *req = decoded;
	struct memshare_resp resp = {};

	if ((req->proc_valid && req->proc != MEMSHARE_MPSS) ||
	    req->client >= MEMSHARE_MAX_CLIENTS) {
		resp.status.error = QMI_ERR_INVALID_ID_V01;
	} else {
		/* Only DIAG has a guaranteed boot-time heap on SM8150. */
		resp.value_valid = 1;
		if (req->client == MEMSHARE_DIAG)
			resp.value = ms->diag.size;
	}

	memshare_reply(ms, sq, txn, MEMSHARE_QUERY, &resp);
}

static void memshare_alloc(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			   struct qmi_txn *txn, const void *decoded)
{
	struct memshare *ms = container_of(qmi, struct memshare, qmi);
	const struct memshare_req *req = decoded;
	struct memshare_resp resp = {};

	if (!req->size) {
		resp.status.error = QMI_ERR_MALFORMED_MSG_V01;
		goto out;
	}
	if (req->proc != MEMSHARE_MPSS || req->client >= MEMSHARE_MAX_CLIENTS) {
		resp.status.error = QMI_ERR_INVALID_ID_V01;
		goto out;
	}

	scoped_guard(mutex, &ms->lock) {
		if (req->client == MEMSHARE_DIAG) {
			if (req->size > ms->diag.size ||
			    !IS_ALIGNED(ms->diag.addr, memshare_align_bytes(req))) {
				resp.status.error = QMI_ERR_NO_MEMORY_V01;
			} else {
				resp.value_valid = 1;
				resp.value = req->sequence;
				resp.block_valid = 1;
				resp.count = 1;
				resp.blocks[0] = ms->diag;
				dev_notice_once(ms->dev,
						"sent %u-byte diagnostic heap reply to modem\n",
						ms->diag.size);
			}
		} else {
			struct memshare_block blk = {};

			if (memshare_alloc_dynamic(ms, req->client, req, &blk)) {
				resp.status.error = QMI_ERR_NO_MEMORY_V01;
			} else {
				resp.value_valid = 1;
				resp.value = req->sequence;
				resp.block_valid = 1;
				resp.count = 1;
				resp.blocks[0] = blk;
			}
		}
	}

out:
	memshare_reply(ms, sq, txn, MEMSHARE_ALLOC, &resp);
}

static int memshare_match_free_client(struct memshare *ms,
				      const struct memshare_req *req)
{
	u32 i;

	if (req->client_valid)
		return req->client < MEMSHARE_MAX_CLIENTS ? req->client : -EINVAL;

	if (req->blocks[0].addr == ms->diag.addr)
		return MEMSHARE_DIAG;

	for (i = 0; i < MEMSHARE_MAX_CLIENTS; i++) {
		if (i != MEMSHARE_DIAG && ms->clients[i].allotted &&
		    ms->clients[i].dma_addr == req->blocks[0].addr)
			return i;
	}

	return -EINVAL;
}

static void memshare_free(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			  struct qmi_txn *txn, const void *decoded)
{
	struct memshare *ms = container_of(qmi, struct memshare, qmi);
	const struct memshare_req *req = decoded;
	struct memshare_resp resp = {};
	int client_id;

	if ((req->proc_valid && req->proc != MEMSHARE_MPSS) ||
	    req->count != 1) {
		resp.status.error = QMI_ERR_INVALID_ID_V01;
		goto out;
	}

	scoped_guard(mutex, &ms->lock) {
		client_id = memshare_match_free_client(ms, req);
		if (client_id < 0) {
			resp.status.error = QMI_ERR_INVALID_ID_V01;
		} else if (client_id == MEMSHARE_DIAG) {
			/* Keep the guaranteed DIAG heap assigned across frees. */
			if (req->blocks[0].addr != ms->diag.addr ||
			    req->blocks[0].size != ms->diag.size)
				resp.status.error = QMI_ERR_INVALID_ID_V01;
		} else {
			struct memshare_client *client = &ms->clients[client_id];

			if (!client->allotted ||
			    req->blocks[0].addr != client->dma_addr)
				resp.status.error = QMI_ERR_INVALID_ID_V01;
			else if (memshare_release_dynamic(ms, client_id))
				resp.status.error = QMI_ERR_INTERNAL_V01;
		}
	}

out:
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

static void memshare_reclaim(void *data)
{
	struct memshare *ms = data;
	u32 i;
	int ret;

	guard(mutex)(&ms->lock);
	for (i = 0; i < MEMSHARE_MAX_CLIENTS; i++) {
		if (i != MEMSHARE_DIAG)
			memshare_release_dynamic(ms, i);
	}

	ret = memshare_assign_range(ms->diag.addr, ms->diag.size,
				    &ms->diag_owners, QCOM_SCM_VMID_HLOS,
				    QCOM_SCM_PERM_RWX);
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

	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	ms = devm_kzalloc(dev, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;

	ms->dev = dev;
	mutex_init(&ms->lock);
	ms->diag_owners = BIT_ULL(QCOM_SCM_VMID_HLOS);
	ms->diag.addr = rmem->base;
	ms->diag.size = rmem->size;

	base = ioremap_wc(rmem->base, rmem->size);
	if (!base)
		return -ENOMEM;
	memset_io(base, 0, rmem->size);
	/* Finish clearing the carveout before transferring ownership. */
	wmb();
	iounmap(base);

	ret = memshare_assign_range(ms->diag.addr, ms->diag.size,
				    &ms->diag_owners, QCOM_SCM_VMID_MSS_MSA,
				    QCOM_SCM_PERM_RW);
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
