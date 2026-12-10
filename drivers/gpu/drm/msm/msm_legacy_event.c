// SPDX-License-Identifier: GPL-2.0-only

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>

#include "msm_drv.h"
#include "msm_gpu.h"

struct msm_legacy_subscription {
	struct list_head node;
	struct drm_msm_event_req req;
};

struct msm_legacy_event {
	struct drm_pending_event pending;
	struct drm_msm_event_resp response;
};

static struct msm_legacy_subscription *
msm_legacy_event_find(struct msm_context *ctx, const struct drm_msm_event_req *req)
{
	struct msm_legacy_subscription *entry;

	list_for_each_entry(entry, &ctx->legacy_events, node)
		if (entry->req.object_id == req->object_id &&
		    entry->req.object_type == req->object_type &&
		    entry->req.event == req->event)
			return entry;

	return NULL;
}

int msm_ioctl_register_legacy_event(struct drm_device *dev, void *data, struct drm_file *file)
{
	const struct drm_msm_event_req *req = data;
	struct msm_context *ctx = file->driver_priv;
	struct msm_legacy_subscription *entry;
	struct drm_mode_object *obj;
	u32 index;

	if (req->event == DRM_EVENT_SDE_POWER) {
		if (req->object_type != DRM_MODE_OBJECT_CRTC)
			return -EINVAL;
	} else if (req->event == DRM_EVENT_PANEL_DEAD) {
		if (req->object_type != DRM_MODE_OBJECT_CONNECTOR)
			return -EINVAL;
	} else {
		return -EOPNOTSUPP;
	}

	obj = drm_mode_object_find(dev, file, req->object_id, req->object_type);
	if (!obj)
		return -ENOENT;

	if (req->object_type == DRM_MODE_OBJECT_CONNECTOR) {
		struct drm_connector *connector = obj_to_connector(obj);

		if (!connector->legacy_lp_property) {
			drm_mode_object_put(obj);
			return -EOPNOTSUPP;
		}
		index = drm_connector_index(connector);
	} else {
		index = drm_crtc_index(obj_to_crtc(obj));
	}
	drm_mode_object_put(obj);

	guard(mutex)(&dev->filelist_mutex);
	if (msm_legacy_event_find(ctx, req))
		return -EALREADY;

	entry = kzalloc_obj(*entry);
	if (!entry)
		return -ENOMEM;

	entry->req.object_id = req->object_id;
	entry->req.object_type = req->object_type;
	entry->req.event = req->event;
	entry->req.client_context = req->client_context;
	entry->req.index = index;
	list_add_tail(&entry->node, &ctx->legacy_events);

	return 0;
}

int msm_ioctl_deregister_legacy_event(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct msm_context *ctx = file->driver_priv;
	struct msm_legacy_subscription *entry;

	guard(mutex)(&dev->filelist_mutex);
	entry = msm_legacy_event_find(ctx, data);
	if (!entry)
		return -ENOENT;

	list_del(&entry->node);
	kfree(entry);
	return 0;
}

void msm_legacy_events_close(struct msm_context *ctx)
{
	struct msm_legacy_subscription *entry, *tmp;

	list_for_each_entry_safe(entry, tmp, &ctx->legacy_events, node) {
		list_del(&entry->node);
		kfree(entry);
	}
}

bool msm_legacy_event_send(struct drm_device *dev, const struct drm_mode_object *obj,
			   u32 type, const void *payload, size_t payload_size)
{
	struct drm_msm_event_req req = {
		.object_id = obj->id,
		.object_type = obj->type,
		.event = type,
	};
	struct drm_file *file;
	bool sent = false;

	/* DRM unlinks each file before releasing its event queues and context. */
	guard(mutex)(&dev->filelist_mutex);
	list_for_each_entry(file, &dev->filelist, lhead) {
		struct msm_legacy_subscription *entry;
		struct drm_mode_object *visible_obj;
		struct msm_legacy_event *event;

		entry = msm_legacy_event_find(file->driver_priv, &req);
		if (!entry)
			continue;

		visible_obj = drm_mode_object_find(dev, file, obj->id, obj->type);
		if (!visible_obj)
			continue;
		drm_mode_object_put(visible_obj);

		event = kzalloc(sizeof(*event) + payload_size, GFP_KERNEL);
		if (!event)
			continue;

		event->response.base.type = type;
		event->response.base.length = sizeof(event->response) + payload_size;
		event->response.info = entry->req;
		memcpy(event->response.data, payload, payload_size);
		if (drm_event_reserve_init(dev, file, &event->pending, &event->response.base)) {
			kfree(event);
			continue;
		}
		drm_send_event(dev, &event->pending);
		sent = true;
	}

	return sent;
}
