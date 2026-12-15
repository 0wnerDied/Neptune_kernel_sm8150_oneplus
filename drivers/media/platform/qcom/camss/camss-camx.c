// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM8150 CamX request manager ABI. */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/compat.h>
#include <linux/iommu.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/pid.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

#include <media/i2c/guacamole-vcm.h>
#include <media/i2c/lc898124ep3.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include <uapi/linux/qcom-cam-req-mgr.h>

#include "../cam-req-mgr-mem.h"
#include "camss.h"
#include "camss-camx-priv.h"
#include "camss-icp.h"

#define CAM_CRM_MAX_EVENTS	30
#define CAM_CRM_MAX_HANDLES	CAM_REQ_MGR_MAX_DEVICES
#define CAM_CRM_MAX_LINKS	4
#define CAM_CRM_MAX_REQUESTS	48
#define CAM_CRM_HANDLE_SLOT	GENMASK(7, 0)
#define CAM_CRM_HANDLE_TYPE	GENMASK(11, 8)
#define CAM_CRM_HANDLE_RANDOM	16

struct camss_camx_link;

struct camss_camx_handle {
	struct camss_camx_link *link;
	const struct camss_camx_timing_ops *timing;
	enum camss_camx_handle_type type;
	s32 id;
	s32 session;
	u8 delay;
};

enum camss_camx_request_mode {
	CAMX_REQUEST_UNSCHEDULED,
	CAMX_REQUEST_INDEPENDENT,
	CAMX_REQUEST_SYNCHRONIZED,
};

struct camss_camx_request {
	struct list_head node;
	struct camx_ife_frame *frame;
	u64 id;
	u64 capture_sof;
	s32 fault_device;
	s32 nop_sensor;
	DECLARE_BITMAP(ready, CAM_CRM_MAX_HANDLES);
	DECLARE_BITMAP(applied, CAM_CRM_MAX_HANDLES);
	DECLARE_BITMAP(apply_early, CAM_CRM_MAX_HANDLES);
	enum camss_camx_request_mode mode;
	u8 extra_sofs;
	bool bubble;
};

struct camss_camx_link {
	struct camss_camx_handle handle;
	struct camss_camx_ife *ife;
	struct camss_camx_link *peer;
	struct list_head requests;
	unsigned int num_requests;
	unsigned int num_devices;
	u64 request_floor;
	DECLARE_BITMAP(timing, CAM_CRM_MAX_HANDLES);
	u32 sof;
	u32 paired_sof;
	u8 delay;
	bool paused;
	struct camss_camx_handle *devices[];
};

static_assert(sizeof(struct cam_req_mgr_link_info) == 524);
static_assert(sizeof(struct cam_req_mgr_unlink_info) == 8);
static_assert(sizeof(struct cam_req_mgr_sched_request) == 24);
static_assert(sizeof(struct cam_req_mgr_sync_mode) == 28);
static_assert(sizeof(struct cam_req_mgr_flush_info) == 24);
static_assert(sizeof(struct cam_req_mgr_link_control) == 24);
static_assert(sizeof(struct cam_req_mgr_frame_event) == 40);
static_assert(sizeof(struct cam_req_mgr_error_event) == 32);

static s32 camss_camx_add_handle(struct camss_camx_file *ctx,
				 struct camss_camx_handle *entry)
{
	/* The legacy ABI encodes link handles as device handles. */
	enum camss_camx_handle_type type = entry->type == CAMX_LINK_HANDLE ?
					 CAMX_DEVICE_HANDLE : entry->type;
	u32 handle = FIELD_PREP(CAM_CRM_HANDLE_TYPE, type) |
		     (u32)get_random_u8() << CAM_CRM_HANDLE_RANDOM;
	u32 slot;
	int ret;

	ret = xa_alloc_cyclic(&ctx->handles, &slot, entry,
			      XA_LIMIT(0, CAM_CRM_MAX_HANDLES - 1),
			      &ctx->next_slot, GFP_KERNEL_ACCOUNT);
	if (ret < 0)
		return ret == -EBUSY ? -ENOSPC : ret;

	entry->id = handle | slot;
	return entry->id;
}

s32 camss_camx_handle_alloc(struct camss_camx_file *ctx,
			    enum camss_camx_handle_type type, s32 session)
{
	struct camss_camx_handle *entry;
	s32 id;

	entry = kzalloc_obj(*entry, GFP_KERNEL_ACCOUNT);
	if (!entry)
		return -ENOMEM;
	entry->type = type;
	entry->session = session;
	id = camss_camx_add_handle(ctx, entry);
	if (id < 0)
		kfree(entry);

	return id;
}

static struct camss_camx_handle *camss_camx_find_handle(struct camss_camx_file *ctx,
							s32 handle)
{
	struct camss_camx_handle *entry = xa_load(&ctx->handles, handle & CAM_CRM_HANDLE_SLOT);

	return entry && entry->id == handle ? entry : NULL;
}

bool camss_camx_handle_is_live(struct camss_camx_file *ctx, s32 handle,
			       enum camss_camx_handle_type type)
{
	struct camss_camx_handle *entry = camss_camx_find_handle(ctx, handle);

	return entry && entry->type == type;
}

void camss_camx_handle_timing(struct camss_camx_file *ctx, s32 handle, u8 delay,
			      const struct camss_camx_timing_ops *ops)
{
	struct camss_camx_handle *entry = camss_camx_find_handle(ctx, handle);

	if (WARN_ON_ONCE(!entry || entry->link || !delay))
		return;
	entry->timing = ops;
	entry->delay = delay;
}

static void camss_camx_cancel_timing(struct camss_camx_file *ctx,
				     struct camss_camx_link *link, u64 request_id)
{
	for (unsigned int i = 0; i < link->num_devices; i++) {
		const struct camss_camx_handle *dev = link->devices[i];

		if (dev->timing)
			dev->timing->cancel(ctx->camx, dev->id, request_id);
	}
}

static void camss_camx_remove_request(struct camss_camx_link *link, struct camss_camx_request *req)
{
	list_del(&req->node);
	link->num_requests--;
	kfree(req);
}

static void camss_camx_cancel_request(struct camss_camx_file *ctx, struct camss_camx_link *link,
				     struct camss_camx_request *req)
{
	camss_camx_cancel_timing(ctx, link, req->id);
	camss_camx_ife_discard_request(req->frame);
	camss_camx_remove_request(link, req);
}

static void camss_camx_discard_pending(struct camss_camx_file *ctx, struct camss_camx_link *link)
{
	struct camss_camx_request *req, *tmp;

	camss_camx_cancel_timing(ctx, link, 0);
	list_for_each_entry_safe(req, tmp, &link->requests, node) {
		camss_camx_ife_discard_request(req->frame);
		camss_camx_remove_request(link, req);
	}
}

static void camss_camx_discard_synchronized(struct camss_camx_file *ctx, struct camss_camx_link *link)
{
	struct camss_camx_request *req, *tmp;

	list_for_each_entry_safe(req, tmp, &link->requests, node)
		if (req->mode == CAMX_REQUEST_SYNCHRONIZED)
			camss_camx_cancel_request(ctx, link, req);
}

static void camss_camx_unpair(struct camss_camx_file *ctx, struct camss_camx_link *link)
{
	struct camss_camx_link *peer = link->peer;

	if (!peer)
		return;
	link->peer = NULL;
	peer->peer = NULL;
	camss_camx_discard_synchronized(ctx, link);
	camss_camx_discard_synchronized(ctx, peer);
}

static void camss_camx_drop_link(struct camss_camx_file *ctx,
				 struct camss_camx_link *link)
{
	unsigned int i;

	camss_camx_unpair(ctx, link);
	camss_camx_ife_cancel_rdi(link->ife, link->handle.id);
	camss_camx_discard_pending(ctx, link);
	for (i = 0; i < link->num_devices; i++)
		link->devices[i]->link = NULL;
	xa_erase(&ctx->handles, link->handle.id & CAM_CRM_HANDLE_SLOT);
	kfree(link);
}

void camss_camx_handle_drop(struct camss_camx_file *ctx, s32 handle)
{
	struct camss_camx_handle *entry = camss_camx_find_handle(ctx, handle);

	if (!entry)
		return;
	if (entry->type == CAMX_LINK_HANDLE) {
		camss_camx_drop_link(ctx, container_of(entry, struct camss_camx_link, handle));
		return;
	}
	if (entry->link)
		camss_camx_drop_link(ctx, entry->link);
	kfree(xa_erase(&ctx->handles, handle & CAM_CRM_HANDLE_SLOT));
}

static int camss_camx_session(struct camss_camx_file *ctx,
			      const struct cam_control *ctl)
{
	void __user *arg = u64_to_user_ptr(ctl->handle);
	struct cam_req_mgr_session_info info;
	s32 handle;

	if (ctl->size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;

	if (ctl->op_code == CAM_REQ_MGR_DESTROY_SESSION) {
		struct camss_camx_handle *entry;
		unsigned long slot;

		if (!camss_camx_handle_is_live(ctx, info.session_hdl, CAMX_SESSION_HANDLE))
			return -ENOENT;
		xa_for_each(&ctx->handles, slot, entry)
			if (entry->session == info.session_hdl)
				return -EBUSY;
		camss_camx_handle_drop(ctx, info.session_hdl);
		return 0;
	}

	handle = camss_camx_handle_alloc(ctx, CAMX_SESSION_HANDLE, 0);
	if (handle < 0)
		return handle;

	info.session_hdl = handle;
	info.reserved = 0;
	if (copy_to_user(arg, &info, sizeof(info))) {
		camss_camx_handle_drop(ctx, handle);
		return -EFAULT;
	}

	return 0;
}

static struct camss_camx_link *camss_camx_find_link(struct camss_camx_file *ctx,
						    s32 session, s32 handle)
{
	struct camss_camx_handle *entry = camss_camx_find_handle(ctx, handle);

	if (!entry || entry->type != CAMX_LINK_HANDLE || entry->session != session)
		return NULL;

	return container_of(entry, struct camss_camx_link, handle);
}

static int camss_camx_create_link(struct camss_camx_file *ctx, void __user *arg, u32 size)
{
	struct cam_req_mgr_link_info __user *user = arg;
	struct cam_req_mgr_link_info info;
	struct camss_camx_handle *entry;
	struct camss_camx_link *link;
	DECLARE_BITMAP(devices, CAM_CRM_MAX_HANDLES) = {};
	unsigned int num_links = 0, i;
	unsigned long slot;
	int ret;

	if (size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, user, sizeof(info)))
		return -EFAULT;
	if (!info.num_devices || info.num_devices > ARRAY_SIZE(info.dev_hdls))
		return -EINVAL;
	if (!camss_camx_handle_is_live(ctx, info.session_hdl, CAMX_SESSION_HANDLE))
		return -ENOENT;

	xa_for_each(&ctx->handles, slot, entry)
		if (entry->type == CAMX_LINK_HANDLE && entry->session == info.session_hdl)
			num_links++;
	if (num_links >= CAM_CRM_MAX_LINKS)
		return -ENOSPC;

	link = kzalloc(struct_size(link, devices, info.num_devices), GFP_KERNEL_ACCOUNT);
	if (!link)
		return -ENOMEM;
	link->handle.type = CAMX_LINK_HANDLE;
	link->handle.session = info.session_hdl;
	link->num_devices = info.num_devices;
	INIT_LIST_HEAD(&link->requests);

	for (i = 0; i < info.num_devices; i++) {
		struct camss_camx_ife *ife;

		entry = camss_camx_find_handle(ctx, info.dev_hdls[i]);
		if (!entry || entry->type != CAMX_DEVICE_HANDLE ||
		    entry->session != info.session_hdl) {
			ret = -ENOENT;
			goto free_link;
		}
		if (entry->link || __test_and_set_bit(entry->id & CAM_CRM_HANDLE_SLOT, devices)) {
			ret = -EBUSY;
			goto free_link;
		}
		link->devices[i] = entry;
		ife = camss_camx_ife_find(ctx->camx, entry->id);
		if (ife) {
			if (link->ife) {
				ret = -EINVAL;
				goto free_link;
			}
			link->ife = ife;
		}
		if (entry->timing) {
			__set_bit(entry->id & CAM_CRM_HANDLE_SLOT, link->timing);
			link->delay = max(link->delay, entry->delay);
		}
	}

	ret = camss_camx_add_handle(ctx, &link->handle);
	if (ret < 0)
		goto free_link;
	for (i = 0; i < link->num_devices; i++)
		link->devices[i]->link = link;
	if (put_user(ret, &user->link_hdl)) {
		camss_camx_drop_link(ctx, link);
		return -EFAULT;
	}

	return 0;

free_link:
	kfree(link);
	return ret;
}

static int camss_camx_unlink(struct camss_camx_file *ctx, void __user *arg, u32 size)
{
	struct cam_req_mgr_unlink_info info;
	struct camss_camx_link *link;

	if (size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;
	link = camss_camx_find_link(ctx, info.session_hdl, info.link_hdl);
	if (!link)
		return -ENOENT;

	camss_camx_drop_link(ctx, link);
	return 0;
}

static struct camss_camx_link *camss_camx_device_link(struct camss_camx *camx, s32 device)
{
	struct camss_camx_handle *entry;

	lockdep_assert_held(&camx->lock);
	if (!camx->owner)
		return NULL;
	entry = camss_camx_find_handle(camx->owner, device);

	return entry && entry->type == CAMX_DEVICE_HANDLE ? entry->link : NULL;
}

static struct camss_camx_request *
camss_camx_find_request(const struct camss_camx_link *link, u64 request_id)
{
	struct camss_camx_request *req;

	list_for_each_entry(req, &link->requests, node) {
		if (req->id == request_id)
			return req;
		if (req->id > request_id)
			break;
	}

	return NULL;
}

static struct camss_camx_request *
camss_camx_get_request(struct camss_camx_link *link, u64 request_id)
{
	struct list_head *before = &link->requests;
	struct camss_camx_request *req;

	if (!request_id || request_id > S64_MAX)
		return ERR_PTR(-EINVAL);
	if (request_id <= link->request_floor)
		return ERR_PTR(-ESTALE);
	list_for_each_entry(req, &link->requests, node) {
		if (request_id == req->id)
			return req;
		if (request_id < req->id) {
			before = &req->node;
			break;
		}
	}
	if (link->num_requests == CAM_CRM_MAX_REQUESTS)
		return ERR_PTR(-ENOSPC);
	req = kzalloc_obj(*req, GFP_KERNEL_ACCOUNT);
	if (!req)
		return ERR_PTR(-ENOMEM);
	req->id = request_id;
	list_add_tail(&req->node, before);
	link->num_requests++;

	return req;
}

static void camss_camx_notify_request_error(struct camss_camx_file *ctx,
					    const struct camss_camx_link *link,
					    s32 device, u64 request_id)
{
	struct v4l2_event event = {
		.id = V4L_EVENT_CAM_REQ_MGR_ERROR,
		.type = V4L_EVENT_CAM_REQ_MGR_EVENT,
	};
	const struct cam_req_mgr_error_event msg = {
		.session_hdl = link->handle.session,
		.error_type = CAM_REQ_MGR_ERROR_TYPE_REQUEST,
		.request_id = request_id,
		.device_hdl = device,
		.link_hdl = link->handle.id,
	};

	memcpy(event.u.data, &msg, sizeof(msg));
	v4l2_event_queue_fh(&ctx->fh, &event);
}

void camss_camx_notify_ife_error(struct camss_camx_ife *ife, s32 handle, u64 request_id)
{
	struct camss_camx *camx = ife->camx;
	const struct camss_camx_link *link = camss_camx_device_link(camx, ife->device);

	if (link && link->handle.id == handle)
		camss_camx_notify_request_error(camx->owner, link, ife->device, request_id);
}

void camss_camx_rdi_rebase(struct camss_camx_ife *ife)
{
	struct camss_camx_link *link = camss_camx_device_link(ife->camx, ife->device);
	struct camss_camx_request *req;

	if (!link)
		return;
	list_for_each_entry(req, &link->requests, node)
		req->capture_sof = 0;
	link->sof = READ_ONCE(ife->sof_sequence);
	link->paired_sof = link->sof;
	if (!link->peer)
		return;
	list_for_each_entry(req, &link->peer->requests, node)
		if (req->mode == CAMX_REQUEST_SYNCHRONIZED)
			req->capture_sof = 0;
	link->peer->paired_sof = link->peer->sof;
}

static void camss_camx_finish_request(struct camss_camx_file *ctx, struct camss_camx_link *link,
				     struct camss_camx_request *req, int error)
{
	link->request_floor = req->id;
	if (error) {
		camss_camx_notify_request_error(ctx, link, req->fault_device ?: link->ife->device,
					       req->id);
		camss_camx_cancel_request(ctx, link, req);
	} else {
		camss_camx_remove_request(link, req);
	}
}

static bool camss_camx_rdi_busy(const struct camss_camx_ife *ife)
{
	return !(ife->paths & BIT(VFE_LINE_PIX)) && atomic_read(&ife->queued_frames);
}

static int camss_camx_arm_status(const struct camss_camx_link *link,
				const struct camss_camx_request *req)
{
	if (req->mode == CAMX_REQUEST_UNSCHEDULED || !req->frame ||
	    camss_camx_rdi_busy(link->ife))
		return -EAGAIN;
	if (link->delay || req->mode == CAMX_REQUEST_SYNCHRONIZED) {
		if (!req->capture_sof || req->capture_sof > (u64)link->sof + 1)
			return -EAGAIN;
		if (req->capture_sof <= link->sof ||
		    (req->mode == CAMX_REQUEST_SYNCHRONIZED &&
		     req->capture_sof <= READ_ONCE(link->ife->sof_sequence)) ||
		    !bitmap_equal(req->applied, link->timing, CAM_CRM_MAX_HANDLES))
			return -ETIME;
	}
	if (req->fault_device)
		return -ETIME;
	if (!camss_camx_ife_can_arm_request(link->ife))
		return -EAGAIN;
	return camss_camx_ife_check_frame(link->ife, req->frame);
}

static bool camss_camx_arm_pair(struct camss_camx *camx, struct camss_camx_link *link,
			       struct camss_camx_request *req)
{
	struct camss_camx_link *peer = link->peer;
	struct camss_camx_request *other;
	int ret, peer_ret;

	if (!peer || peer->paused || READ_ONCE(peer->ife->rdi_recovering))
		return false;
	if (req->id <= peer->request_floor) {
		camss_camx_finish_request(camx->owner, link, req, -ETIME);
		return true;
	}
	other = list_first_entry_or_null(&peer->requests, struct camss_camx_request, node);
	if (!other || other->id != req->id || other->mode != CAMX_REQUEST_SYNCHRONIZED)
		return false;
	if (camss_camx_rdi_busy(link->ife) || camss_camx_rdi_busy(peer->ife))
		return false;

	ret = camss_camx_arm_status(link, req);
	peer_ret = camss_camx_arm_status(peer, other);
	if ((ret && ret != -EAGAIN) || (peer_ret && peer_ret != -EAGAIN)) {
		int error = ret && ret != -EAGAIN ? ret : peer_ret;

		camss_camx_finish_request(camx->owner, link, req, error);
		camss_camx_finish_request(camx->owner, peer, other, error);
		return true;
	}
	if (ret || peer_ret)
		return false;

	camss_camx_ife_arm_request(link->ife, req->frame, link->handle.id, req->bubble);
	camss_camx_ife_arm_request(peer->ife, other->frame, peer->handle.id, other->bubble);
	camss_camx_finish_request(camx->owner, link, req, 0);
	camss_camx_finish_request(camx->owner, peer, other, 0);

	return true;
}

static void camss_camx_arm_link(struct camss_camx *camx, struct camss_camx_link *link)
{
	struct camss_camx_request *req, *tmp;

	if (!link || !link->ife || link->paused || READ_ONCE(link->ife->rdi_recovering))
		return;
	list_for_each_entry_safe(req, tmp, &link->requests, node) {
		int ret;

		if (req->mode == CAMX_REQUEST_SYNCHRONIZED) {
			if (!camss_camx_arm_pair(camx, link, req))
				break;
			continue;
		}
		ret = camss_camx_arm_status(link, req);
		if (ret == -EAGAIN)
			break;
		if (!ret)
			camss_camx_ife_arm_request(link->ife, req->frame,
						   link->handle.id, req->bubble);
		camss_camx_finish_request(camx->owner, link, req, ret);
	}
}

void camss_camx_arm_pending(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;

	camss_camx_arm_link(camx, camss_camx_device_link(camx, ife->device));
}

void camss_camx_cancel_pending(struct camss_camx *camx, s32 device)
{
	struct camss_camx_link *link = camss_camx_device_link(camx, device);

	if (link) {
		if (link->peer) {
			camss_camx_discard_synchronized(camx->owner, link->peer);
			link->peer->paired_sof = link->peer->sof;
		}
		camss_camx_discard_pending(camx->owner, link);
		link->request_floor = 0;
		link->sof = 0;
		link->paired_sof = 0;
	}
}

int camss_camx_stage_device_request(struct camss_camx *camx, s32 device, u64 request_id,
				    enum camss_camx_frame_timing timing)
{
	struct camss_camx_link *link = camss_camx_device_link(camx, device);
	unsigned int slot = device & CAM_CRM_HANDLE_SLOT;
	struct camss_camx_request *req;

	if (!link || !test_bit(slot, link->timing))
		return -ENOLINK;
	req = camss_camx_get_request(link, request_id);
	if (IS_ERR(req))
		return PTR_ERR(req);
	if (__test_and_set_bit(slot, req->ready))
		return -EALREADY;

	if (timing == CAMX_FRAME_TIMING_SENSOR_NOP)
		req->nop_sensor = device;

	/* Leave an idle SOF before firing and settle for another after OFF. */
	if (timing == CAMX_FRAME_TIMING_FLASH_OFF) {
		__set_bit(slot, req->apply_early);
		req->extra_sofs = 2;
	} else if (timing == CAMX_FRAME_TIMING_FLASH_FIRE && !req->extra_sofs) {
		req->extra_sofs = 1;
	}

	return 0;
}

int camss_camx_stage_ife_init(struct camss_camx_ife *ife, u64 request_id)
{
	struct camss_camx_link *link = camss_camx_device_link(ife->camx, ife->device);
	struct camss_camx_request *req;

	if (!link || link->ife != ife)
		return 0;

	/*
	 * A second INIT can supply the first scheduled frame. Only transfer
	 * it to an existing schedule. A standalone INIT still primes VFE.
	 */
	req = camss_camx_find_request(link, request_id);
	if (!req || req->mode == CAMX_REQUEST_UNSCHEDULED)
		return 0;
	if (req->frame)
		return -EALREADY;

	req->frame = ife->init_frame;
	ife->init_frame = NULL;

	return 0;
}

int camss_camx_stage_ife_request(struct camss_camx *camx, s32 device,
				 u64 request_id, struct camx_ife_frame *frame)
{
	struct camss_camx_link *link = camss_camx_device_link(camx, device);
	struct camss_camx_request *req;

	if (!link || !link->ife || link->ife->device != device)
		return -ENOLINK;
	req = camss_camx_get_request(link, request_id);
	if (IS_ERR(req))
		return PTR_ERR(req);
	if (req->frame)
		return -EALREADY;
	req->frame = frame;
	camss_camx_arm_link(camx, link);

	return 0;
}

static int camss_camx_schedule(struct camss_camx *camx, void __user *arg, u32 size)
{
	struct cam_req_mgr_sched_request info;
	struct camss_camx_request *req;
	struct camss_camx_link *link;
	enum camss_camx_request_mode mode;

	if (size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;
	if (info.req_id <= 0 || info.bubble_enable < 0 || info.bubble_enable > 1)
		return -EINVAL;
	if (info.sync_mode != CAM_REQ_MGR_SYNC_MODE_NO_SYNC &&
	    info.sync_mode != CAM_REQ_MGR_SYNC_MODE_SYNC)
		return -EINVAL;
	link = camss_camx_find_link(camx->owner, info.session_hdl, info.link_hdl);
	if (!link)
		return -ENOENT;
	if (!link->ife)
		return -ENOLINK;

	mode = info.sync_mode == CAM_REQ_MGR_SYNC_MODE_SYNC ?
	       CAMX_REQUEST_SYNCHRONIZED : CAMX_REQUEST_INDEPENDENT;
	if (mode == CAMX_REQUEST_SYNCHRONIZED && !link->peer)
		return -ENOLINK;
	if (link->peer) {
		const struct camss_camx_request *other;

		if (mode == CAMX_REQUEST_SYNCHRONIZED && (u64)info.req_id <= link->peer->request_floor)
			return -ESTALE;
		other = camss_camx_find_request(link->peer, info.req_id);
		if (other && other->mode != CAMX_REQUEST_UNSCHEDULED && other->mode != mode)
			return -EINVAL;
	}
	req = camss_camx_get_request(link, info.req_id);
	if (IS_ERR(req))
		return PTR_ERR(req);
	if (req->mode != CAMX_REQUEST_UNSCHEDULED)
		return -EALREADY;
	req->bubble = info.bubble_enable;
	req->mode = mode;
	camss_camx_arm_link(camx, link);

	return 0;
}

static int camss_camx_flush(struct camss_camx *camx, void __user *arg, u32 size)
{
	struct cam_req_mgr_flush_info info;
	struct camss_camx_link *link;
	struct camss_camx_request *req, *other = NULL;

	if (size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;
	if (info.reserved || info.flush_type > CAM_REQ_MGR_FLUSH_TYPE_CANCEL_REQ)
		return -EINVAL;
	link = camss_camx_find_link(camx->owner, info.session_hdl, info.link_hdl);
	if (!link)
		return -ENOENT;

	if (info.flush_type == CAM_REQ_MGR_FLUSH_TYPE_ALL) {
		camss_camx_ife_cancel_rdi(link->ife, link->handle.id);
		if (link->peer)
			camss_camx_discard_synchronized(camx->owner, link->peer);
		camss_camx_discard_pending(camx->owner, link);
		if (info.req_id > 0)
			link->request_floor = max(link->request_floor, (u64)info.req_id);
		return 0;
	}
	if (info.req_id <= 0)
		return -EINVAL;
	if ((u64)info.req_id <= link->request_floor)
		return -EBUSY;
	req = camss_camx_find_request(link, info.req_id);
	if (link->peer)
		other = camss_camx_find_request(link->peer, info.req_id);
	if (other && (other->mode == CAMX_REQUEST_SYNCHRONIZED ||
		      (req && req->mode == CAMX_REQUEST_SYNCHRONIZED)))
		camss_camx_cancel_request(camx->owner, link->peer, other);
	else if (!req)
		return -ENOENT;

	if (req)
		camss_camx_cancel_request(camx->owner, link, req);
	camss_camx_arm_link(camx, link);
	camss_camx_arm_link(camx, link->peer);

	return 0;
}

static int camss_camx_sync_config(struct camss_camx *camx, void __user *arg, u32 size)
{
	struct cam_req_mgr_sync_mode info;
	struct camss_camx_link *link, *peer;

	if (size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;
	/* The legacy ioctl always reads both link handles. */
	if (info.num_links < 0 || info.num_links > CAM_REQ_MGR_MAX_SYNC_LINKS ||
	    (info.sync_mode != CAM_REQ_MGR_SYNC_MODE_NO_SYNC &&
	     info.sync_mode != CAM_REQ_MGR_SYNC_MODE_SYNC) ||
	    !info.link_hdls[0] || !info.link_hdls[1] ||
	    info.link_hdls[0] == info.link_hdls[1])
		return -EINVAL;
	link = camss_camx_find_link(camx->owner, info.session_hdl, info.link_hdls[0]);
	peer = camss_camx_find_link(camx->owner, info.session_hdl, info.link_hdls[1]);
	if (!link || !peer)
		return -ENOENT;
	if (!link->ife || !peer->ife)
		return -ENOLINK;

	if (info.sync_mode == CAM_REQ_MGR_SYNC_MODE_NO_SYNC) {
		camss_camx_unpair(camx->owner, link);
		camss_camx_arm_link(camx, link);
		camss_camx_arm_link(camx, peer);
		return 0;
	}
	if (link->peer == peer)
		return 0;
	if (link->peer || peer->peer)
		return -EBUSY;

	link->peer = peer;
	peer->peer = link;
	link->paired_sof = link->sof;
	peer->paired_sof = peer->sof;

	return 0;
}

static int camss_camx_control_links(struct camss_camx *camx, void __user *arg, u32 size)
{
	struct camss_camx_link *links[CAM_REQ_MGR_MAX_CONTROL_LINKS];
	struct cam_req_mgr_link_control info;
	int i;

	if (size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;
	/* The legacy HAL leaves the unused link-control word set to -1. */
	if (info.num_links <= 0 || info.num_links > CAM_REQ_MGR_MAX_CONTROL_LINKS ||
	    (info.ops != CAM_REQ_MGR_LINK_ACTIVATE && info.ops != CAM_REQ_MGR_LINK_DEACTIVATE))
		return -EINVAL;

	for (i = 0; i < info.num_links; i++) {
		links[i] = camss_camx_find_link(camx->owner, info.session_hdl, info.link_hdls[i]);
		if (!links[i])
			return -ENOENT;
	}
	for (i = 0; i < info.num_links; i++) {
		links[i]->paused = info.ops == CAM_REQ_MGR_LINK_DEACTIVATE;
		if (links[i]->paused)
			links[i]->paired_sof = links[i]->sof;
		camss_camx_arm_link(camx, links[i]);
	}

	return 0;
}

static bool camss_camx_request_ready(const struct camss_camx_link *link,
				     const struct camss_camx_request *req)
{
	return req->mode != CAMX_REQUEST_UNSCHEDULED && req->frame &&
	       bitmap_equal(req->ready, link->timing, CAM_CRM_MAX_HANDLES);
}

static u64 camss_camx_next_sof(const struct camss_camx_link *link)
{
	return (u64)link->sof + max_t(u8, link->delay, 1);
}

static bool camss_camx_assign_pair(struct camss_camx_link *link,
				  struct camss_camx_request *req, u64 next_sof)
{
	struct camss_camx_link *peer = link->peer;
	u64 peer_sof = camss_camx_next_sof(peer);
	struct camss_camx_request *other;
	u64 lead;

	list_for_each_entry(other, &peer->requests, node) {
		if (other->id == req->id) {
			if (other->mode != CAMX_REQUEST_SYNCHRONIZED ||
			    !camss_camx_request_ready(peer, other))
				return false;

			/* Use the longer pipeline lead from the two observed SOFs. */
			lead = max(next_sof - link->sof + req->extra_sofs,
				   peer_sof - peer->sof + other->extra_sofs);
			req->capture_sof = link->sof + lead;
			other->capture_sof = peer->sof + lead;
			return true;
		}
		if (other->id > req->id || !other->capture_sof)
			break;
		peer_sof = max(peer_sof, other->capture_sof + 1);
	}

	return false;
}

/*
 * An empty sensor packet has no register latency. Only fill the next idle
 * slot when every other device can still meet its own pipeline delay.
 */
static bool camss_camx_can_fill_sof(const struct camss_camx_link *link,
				    const struct camss_camx_request *req)
{
	if (!req->nop_sensor || req->extra_sofs || !link->request_floor ||
	    link->delay != 2 || link->peer || link->ife->hfr.period ||
	    !(link->ife->paths & BIT(VFE_LINE_PIX)) ||
	    !list_is_first(&req->node, &link->requests))
		return false;

	for (unsigned int i = 0; i < link->num_devices; i++) {
		const struct camss_camx_handle *dev = link->devices[i];

		if (dev->timing && dev->delay > 1 && dev->id != req->nop_sensor)
			return false;
	}

	return true;
}

static void camss_camx_apply_timing(struct camss_camx *camx, struct camss_camx_link *link,
				    bool assign_pairs)
{
	/* Apply the longest sensor pipeline first and arm IFE one frame ahead. */
	u64 next_sof = camss_camx_next_sof(link);
	struct camss_camx_request *req;

	list_for_each_entry(req, &link->requests, node) {
		bool fill = false;

		if (!camss_camx_request_ready(link, req))
			break;
		if (req->mode == CAMX_REQUEST_SYNCHRONIZED &&
		    (!link->peer || READ_ONCE(link->peer->ife->rdi_recovering)))
			break;
		if (!req->capture_sof) {
			if (req->mode == CAMX_REQUEST_SYNCHRONIZED) {
				if (!assign_pairs || !camss_camx_assign_pair(link, req, next_sof))
					break;
			} else if (camss_camx_can_fill_sof(link, req)) {
				req->capture_sof = (u64)link->sof + 1;
				fill = true;
			} else if (link->delay) {
				req->capture_sof = next_sof + req->extra_sofs;
			} else {
				break;
			}
		}
		next_sof = max(next_sof, req->capture_sof + 1);
		if (req->fault_device || req->capture_sof <= link->sof)
			continue;

		for (unsigned int i = 0; i < link->num_devices; i++) {
			const struct camss_camx_handle *dev = link->devices[i];
			unsigned int slot = dev->id & CAM_CRM_HANDLE_SLOT;
			unsigned int delay = dev->delay + test_bit(slot, req->apply_early);
			int ret;

			if (fill && dev->id == req->nop_sensor)
				delay = 1;
			if (!dev->timing || test_bit(slot, req->applied) ||
			    req->capture_sof != (u64)link->sof + delay)
				continue;
			ret = dev->timing->apply(camx, dev->id, req->id);
			if (ret) {
				req->fault_device = dev->id;
				break;
			}
			__set_bit(slot, req->applied);
		}
	}
}

static void camss_camx_update_sof(struct camss_camx *camx, struct camss_camx_link *link)
{
	struct camss_camx_link *peer = link->peer;
	bool pair = peer && !peer->paused && peer->ife->state == CAMX_IFE_STREAMING &&
		    !READ_ONCE(peer->ife->rdi_recovering) &&
		    peer->sof != peer->paired_sof && link->sof != link->paired_sof &&
		    peer->sof == READ_ONCE(peer->ife->sof_sequence);

	camss_camx_apply_timing(camx, link, pair);
	if (pair) {
		link->paired_sof = link->sof;
		peer->paired_sof = peer->sof;
		camss_camx_apply_timing(camx, peer, true);
		camss_camx_apply_timing(camx, link, false);
	}
	camss_camx_arm_link(camx, link);
	if (pair)
		camss_camx_arm_link(camx, peer);
}

void camss_camx_request_sof(struct camss_camx_ife *ife, const struct camx_ife_sof *sof)
{
	struct camss_camx *camx = ife->camx;
	struct camss_camx_link *link = camss_camx_device_link(camx, ife->device);
	struct v4l2_event event = {
		.id = V4L_EVENT_CAM_REQ_MGR_SOF,
		.type = V4L_EVENT_CAM_REQ_MGR_EVENT,
	};
	struct cam_req_mgr_frame_event msg = {
		.request_id = sof->request_id,
		.frame_id = sof->sequence,
		.timestamp = sof->qtimer_ns,
	};

	if (!link || link->paused)
		return;
	if (sof->event != CAMX_SOF_TIMESTAMP &&
	    sof->sequence != link->sof && sof->sequence == READ_ONCE(ife->sof_sequence)) {
		link->sof = sof->sequence;
		if ((link->delay || link->peer) && !READ_ONCE(ife->rdi_recovering))
			camss_camx_update_sof(camx, link);
	}
	if (sof->event == CAMX_SOF_TICK)
		return;
	msg.session_hdl = link->handle.session;
	msg.link_hdl = link->handle.id;
	memcpy(event.u.data, &msg, sizeof(msg));
	v4l2_event_queue_fh(&camx->owner->fh, &event);
	msg.timestamp = sof->boot_ns;
	event.id = V4L_EVENT_CAM_REQ_MGR_SOF_BOOT_TS;
	memcpy(event.u.data, &msg, sizeof(msg));
	v4l2_event_queue_fh(&camx->owner->fh, &event);
}

static int camss_camx_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct camss_camx *camx = video_get_drvdata(video);
	struct cam_crm_context contexts[] = {
		{ .dev = video->dev_parent, .token = CAM_CRM_DMA_TOKEN },
		{ .token = CAM_CRM_ICP_DMA_TOKEN },
		{ .token = CAM_CRM_JPEG_DMA_TOKEN },
		{ .token = CAM_CRM_FD_DMA_TOKEN },
		{ .token = CAM_CRM_LRME_DMA_TOKEN },
	};
	struct camss_camx_file *ctx;
	unsigned int i, count = 1;
	int ret;

	mutex_lock(&camx->lock);
	if (!camx->online) {
		ret = -ENODEV;
		goto unlock;
	}
	if (camx->owner) {
		ret = -EALREADY;
		goto unlock;
	}

	ctx = kzalloc_obj(*ctx, GFP_KERNEL_ACCOUNT);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}

	contexts[1].dev = camss_camx_icp_dma_dev(camx);
	contexts[1].shared = camss_icp_shared_pool(camx->icp.hw);
	contexts[2].dev = camss_camx_jpeg_dma_dev(camx);
	contexts[3].dev = camss_camx_fd_dma_dev(camx);
	contexts[4].dev = camss_camx_lrme_dma_dev(camx);
	for (i = 1; i < ARRAY_SIZE(contexts); i++)
		if (contexts[i].dev)
			contexts[count++] = contexts[i];
	ctx->mem = cam_crm_mem_open(contexts, count);
	if (IS_ERR(ctx->mem)) {
		ret = PTR_ERR(ctx->mem);
		if (ret == -EPROBE_DEFER)
			ret = -ENODEV;
		kfree(ctx);
		goto unlock;
	}

	xa_init_flags(&ctx->handles, XA_FLAGS_ALLOC);
	ctx->camx = camx;
	ctx->tgid = get_task_pid(current, PIDTYPE_TGID);
	ctx->generation = ++camx->generation;
	v4l2_fh_init(&ctx->fh, video);
	v4l2_fh_add(&ctx->fh, file);
	camx->owner = ctx;
	ret = 0;

unlock:
	mutex_unlock(&camx->lock);
	return ret;
}

static int camss_camx_release(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camss_camx_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct camss_camx_handle *entry;
	unsigned long slot;

	mutex_lock(&camx->lock);
	camss_camx_ife_release(camx);
	camss_camx_icp_release(camx);
	camss_camx_jpeg_release(camx);
	camss_camx_fd_release(camx);
	camss_camx_lrme_release(camx);
	camss_camx_flash_release(camx);
	camss_camx_ois_release(camx);
	camss_camx_actuators_release(camx);
	camss_camx_eeproms_release(camx);
	camss_camx_sensors_release(camx);
	camss_camx_csiphy_release_all(camx);
	xa_for_each(&ctx->handles, slot, entry)
		camss_camx_handle_drop(ctx, entry->id);
	if (ctx->mem)
		cam_crm_mem_close(ctx->mem);
	camx->owner = NULL;
	mutex_unlock(&camx->lock);

	put_pid(ctx->tgid);
	xa_destroy(&ctx->handles);
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);

	return 0;
}

static long camss_camx_ioctl(struct file *file, unsigned int cmd,
			     unsigned long user_arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camss_camx_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct cam_control ctl;
	long ret;

	if (cmd != VIDIOC_CAM_CONTROL)
		return video_ioctl2(file, cmd, user_arg);
	if (copy_from_user(&ctl, (void __user *)user_arg, sizeof(ctl)))
		return -EFAULT;
	/* Legacy CamX leaves the request manager pointer type unset. */
	if ((ctl.handle_type && ctl.handle_type != CAM_HANDLE_USER_POINTER) ||
	    !ctl.handle || ctl.reserved)
		return -EINVAL;

	mutex_lock(&camx->lock);
	if (!camx->online) {
		ret = -ENODEV;
	} else if (ctl.op_code == CAM_REQ_MGR_CREATE_SESSION ||
		   ctl.op_code == CAM_REQ_MGR_DESTROY_SESSION) {
		ret = camss_camx_session(ctx, &ctl);
	} else if (ctl.op_code == CAM_REQ_MGR_LINK || ctl.op_code == CAM_REQ_MGR_LINK_V2) {
		ret = camss_camx_create_link(ctx, u64_to_user_ptr(ctl.handle), ctl.size);
	} else if (ctl.op_code == CAM_REQ_MGR_UNLINK) {
		ret = camss_camx_unlink(ctx, u64_to_user_ptr(ctl.handle), ctl.size);
	} else if (ctl.op_code == CAM_REQ_MGR_SCHED_REQ) {
		ret = camss_camx_schedule(camx, u64_to_user_ptr(ctl.handle), ctl.size);
	} else if (ctl.op_code == CAM_REQ_MGR_FLUSH_REQ) {
		ret = camss_camx_flush(camx, u64_to_user_ptr(ctl.handle), ctl.size);
	} else if (ctl.op_code == CAM_REQ_MGR_SYNC_MODE) {
		ret = camss_camx_sync_config(camx, u64_to_user_ptr(ctl.handle), ctl.size);
	} else if (ctl.op_code == CAM_REQ_MGR_LINK_CONTROL) {
		ret = camss_camx_control_links(camx, u64_to_user_ptr(ctl.handle), ctl.size);
	} else {
		ret = cam_crm_mem_ioctl(ctx->mem, &ctl);
		if (ret == -ENOIOCTLCMD)
			ret = -ENOTTY;
	}
	mutex_unlock(&camx->lock);

	return ret;
}

#ifdef CONFIG_COMPAT
static long camss_camx_compat_ioctl(struct file *file, unsigned int cmd,
				    unsigned long user_arg)
{
	return camss_camx_ioctl(file, cmd, (unsigned long)compat_ptr(user_arg));
}

long camss_camx_subdev_compat_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
				    unsigned long arg)
{
	void __user *ptr = compat_ptr(arg);
	struct cam_control control;
	long ret;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOIOCTLCMD;
	if (copy_from_user(&control, ptr, sizeof(control)))
		return -EFAULT;

	ret = v4l2_subdev_call(sd, core, ioctl, cmd, &control);
	if (!ret && copy_to_user(ptr, &control, sizeof(control)))
		return -EFAULT;

	return ret;
}
#endif

static int camss_camx_subscribe(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	if (sub->type != V4L_EVENT_CAM_REQ_MGR_EVENT ||
	    sub->id > V4L_EVENT_CAM_REQ_MGR_SOF_BOOT_TS)
		return -EINVAL;

	return v4l2_event_subscribe(fh, sub, CAM_CRM_MAX_EVENTS, NULL);
}

static int camx_subdev_subscribe(struct v4l2_fh *fh,
				 const struct v4l2_event_subscription *sub)
{
	return v4l2_event_subscribe(fh, sub, CAMX_SUBDEV_MAX_EVENTS, NULL);
}

static const struct v4l2_ioctl_ops camx_subdev_ioctl_ops = {
	.vidioc_subscribe_event = camx_subdev_subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

long camss_camx_event_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case VIDIOC_SUBSCRIBE_EVENT:
	case VIDIOC_UNSUBSCRIBE_EVENT:
	case VIDIOC_DQEVENT:
		return video_ioctl2(file, cmd, arg);
	default:
		return -ENOTTY;
	}
}

__poll_t camss_camx_poll(struct file *file, struct poll_table_struct *wait)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);

	poll_wait(file, &fh->wait, wait);

	return v4l2_event_pending(fh) ? EPOLLPRI : 0;
}

static const struct v4l2_ioctl_ops camss_camx_ioctl_ops = {
	.vidioc_subscribe_event = camss_camx_subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations camss_camx_fops = {
	.owner = THIS_MODULE,
	.open = camss_camx_open,
	.release = camss_camx_release,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camss_camx_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camss_camx_compat_ioctl,
#endif
};

static void camss_camx_free(struct v4l2_device *v4l2)
{
	struct camss_camx *camx = container_of(v4l2, typeof(*camx), v4l2);

	media_device_cleanup(&camx->media);
	mutex_destroy(&camx->lock);
	kfree(camx);
}

int camss_camx_register_devnode(struct camss_camx *camx, struct video_device *video,
				u32 function)
{
	struct media_link *link;
	int ret;

	video->v4l2_dev = &camx->v4l2;
	video->ioctl_ops = &camx_subdev_ioctl_ops;
	ret = video_register_device(video, VFL_TYPE_SUBDEV, -1);
	if (ret) {
		video->release(video);
		return ret;
	}
	if (!video->intf_devnode) {
		ret = -ENOMEM;
		goto unregister_video;
	}

	video->entity.name = video_device_node_name(video);
	video->entity.function = function;
	video->entity.info.dev.major = VIDEO_MAJOR;
	video->entity.info.dev.minor = video->minor;
	ret = media_device_register_entity(&camx->media, &video->entity);
	if (ret) {
		video->entity.function = MEDIA_ENT_F_UNKNOWN;
		goto unregister_video;
	}

	scoped_guard(mutex, &camx->media.graph_mutex)
		link = media_create_intf_link(&video->entity, &video->intf_devnode->intf,
					      MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (link)
		return 0;

	ret = -ENOMEM;
unregister_video:
	video_unregister_device(video);
	return ret;
}

static void camx_lens_notify(struct v4l2_subdev *sd, unsigned int event, void *arg)
{
	struct camss *camss = container_of(sd->v4l2_dev, struct camss, v4l2_dev);
	int ret;

	switch (event) {
	case GUACAMOLE_VCM_REGISTERED:
		ret = camss_camx_actuator_register(camss->camx, sd);
		break;
	case LC898124EP3_REGISTERED:
		ret = camss_camx_ois_register(camss->camx, sd);
		break;
	case GUACAMOLE_VCM_UNREGISTERED:
		camss_camx_actuator_unregister(camss->camx, sd);
		return;
	case LC898124EP3_UNREGISTERED:
		camss_camx_ois_unregister(camss->camx, sd);
		return;
	default:
		return;
	}

	if (ret)
		dev_warn(sd->dev, "CamX lens unavailable: %pe\n", ERR_PTR(ret));
}

static int camss_camx_init(struct camss *camss)
{
	struct device *dev = camss->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct camss_camx *camx;
	struct video_device *video;
	int ret;

	if (!domain || !iommu_is_dma_domain(domain))
		return -ENODEV;

	camx = kzalloc_flex(*camx, csiphys, camss->res->csiphy_num);
	if (!camx)
		return -ENOMEM;

	mutex_init(&camx->lock);
	camx->media.dev = dev;
	strscpy(camx->media.model, CAM_REQ_MGR_VNODE_NAME);
	strscpy(camx->media.driver_name, CAM_REQ_MGR_VNODE_NAME);
	media_device_init(&camx->media);
	camx->v4l2.mdev = &camx->media;
	camx->v4l2.release = camss_camx_free;
	ret = v4l2_device_register(dev, &camx->v4l2);
	if (ret) {
		camss_camx_free(&camx->v4l2);
		return ret;
	}

	video = video_device_alloc();
	if (!video) {
		ret = -ENOMEM;
		goto unregister_v4l2;
	}

	strscpy(video->name, CAM_REQ_MGR_VNODE_NAME);
	video->release = video_device_release;
	video->device_caps = V4L2_CAP_IO_MC;
	video->v4l2_dev = &camx->v4l2;
	video->fops = &camss_camx_fops;
	video->ioctl_ops = &camss_camx_ioctl_ops;
	video_set_drvdata(video, camx);
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(video);
		goto unregister_v4l2;
	}
	if (!video->entity.graph_obj.mdev) {
		ret = -ENOMEM;
		goto unregister_video;
	}

	/* The HAL enumerates entity 1 and opens the reported name in /dev. */
	video->entity.name = video_device_node_name(video);
	video->entity.function = MEDIA_ENT_F_OLD_BASE;
	ret = camss_camx_cpas_register(dev, &camx->v4l2, &camx->cpas);
	if (ret)
		goto unregister_video;

	ret = camss_camx_ife_register(camss, camx);
	if (ret)
		goto unregister_video;

	ret = camss_camx_csiphy_register(camss, camx);
	if (ret)
		goto unregister_ife;

	ret = camss_camx_icp_register(camss, camx);
	if (ret)
		goto unregister_csiphy;

	ret = camss_camx_jpeg_register(camss, camx);
	if (ret)
		goto unregister_icp;

	ret = camss_camx_fd_register(camss, camx);
	if (ret)
		goto unregister_jpeg;

	ret = camss_camx_lrme_register(camss, camx);
	if (ret)
		goto unregister_fd;

	ret = camss_camx_flash_register(camss, camx);
	if (ret)
		goto unregister_lrme;

	camx->video = video;
	mutex_lock(&camx->lock);
	ret = media_device_register(&camx->media);
	if (!ret) {
		camss->camx = camx;
		camx->online = true;
	}
	mutex_unlock(&camx->lock);
	if (!ret) {
		camss->v4l2_dev.notify = camx_lens_notify;
		return 0;
	}

	camss_camx_flash_unregister(camx);
unregister_lrme:
	camss_camx_lrme_unregister(camx);
unregister_fd:
	camss_camx_fd_unregister(camx);
unregister_jpeg:
	camss_camx_jpeg_unregister(camx);
unregister_icp:
	camss_camx_icp_unregister(camx);
unregister_csiphy:
	camss_camx_csiphy_unregister(camx);
unregister_ife:
	video_unregister_device(camx->ife_node);
unregister_video:
	video_unregister_device(video);
unregister_v4l2:
	v4l2_device_unregister(&camx->v4l2);
	v4l2_device_put(&camx->v4l2);

	return ret;
}

void camss_camx_register(struct camss *camss)
{
	int ret;

	if (camss->res->version != CAMSS_8150)
		return;

	ret = camss_camx_init(camss);
	if (ret)
		dev_warn(camss->dev, "CamX request manager unavailable: %pe\n",
			 ERR_PTR(ret));
}

void camss_camx_unregister(struct camss *camss)
{
	struct camss_camx *camx = camss->camx;

	if (!camx)
		return;

	camss->v4l2_dev.notify = NULL;
	camss_camx_unbind_sensor(camss, NULL);
	camss->camx = NULL;
	mutex_lock(&camx->lock);
	camx->online = false;
	camss_camx_ife_release(camx);
	camss_camx_csiphy_release_all(camx);
	camss_camx_icp_release(camx);
	camss_camx_jpeg_release(camx);
	camss_camx_fd_release(camx);
	camss_camx_lrme_release(camx);
	if (camx->owner) {
		cam_crm_mem_close(camx->owner->mem);
		camx->owner->mem = NULL;
	}
	mutex_unlock(&camx->lock);

	camss_camx_ife_flush_work(camx);
	camss_camx_flash_unregister(camx);
	camss_camx_lrme_unregister(camx);
	camss_camx_fd_unregister(camx);
	camss_camx_jpeg_unregister(camx);
	camss_camx_icp_unregister(camx);
	camss_camx_csiphy_unregister(camx);
	media_device_unregister(&camx->media);
	video_unregister_device(camx->ife_node);
	video_unregister_device(camx->video);
	v4l2_device_unregister(&camx->v4l2);
	v4l2_device_put(&camx->v4l2);
}
