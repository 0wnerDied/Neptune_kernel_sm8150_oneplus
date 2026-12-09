// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm legacy CamX fence synchronization.
 *
 * The userspace ABI follows the SM8150 cam_sync driver.
 */

#include <linux/bitmap.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/dma-fence-array.h>
#include <linux/dma-fence.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rcupdate.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

#include <media/media-device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include <uapi/linux/qcom-cam-sync.h>

#include "cam-sync.h"

#define CAM_SYNC_MAX_OBJS	2048
#define CAM_SYNC_MAX_EVENTS	50
#define CAM_SYNC_RETIRED	XA_MARK_0

struct cam_sync_session {
	struct v4l2_fh fh;
	/* Serialize the handle table and hide partially copied results. */
	struct mutex mutex;
	struct xarray handles;
	struct pid *tgid;
};

struct cam_sync_handle {
	struct rcu_head rcu;
	struct dma_fence *fence;
	struct dma_fence_cb signaled;
	struct v4l2_fh *fh;
	struct list_head payload_list;
	/* Protect payloads and status against the fence callback. */
	spinlock_t payload_lock;
	u64 inline_payload[CAM_SYNC_USER_PAYLOAD_SIZE];
	int id;
	int status;
	bool has_inline_payload;
	bool retired;
};

struct cam_sync_payload {
	struct list_head node;
	u64 data[CAM_SYNC_USER_PAYLOAD_SIZE];
};

static DEFINE_MUTEX(cam_sync_session_lock);
static struct cam_sync_session __rcu *cam_sync_active;
static struct media_device cam_sync_media;
static struct v4l2_device cam_sync_v4l2;

static const char *cam_sync_fence_name(struct dma_fence *fence)
{
	return CAM_SYNC_DEVICE_NAME;
}

static const struct dma_fence_ops cam_sync_fence_ops = {
	.get_driver_name = cam_sync_fence_name,
	.get_timeline_name = cam_sync_fence_name,
};

static void cam_sync_event(struct cam_sync_handle *handle, const u64 *payload)
{
	struct v4l2_event event = {
		.type = CAM_SYNC_V4L_EVENT,
		.id = CAM_SYNC_V4L_EVENT_ID_CB_TRIG,
	};
	struct cam_sync_ev_header header = {
		.sync_obj = handle->id,
		.status = handle->status < 0 ? CAM_SYNC_STATE_SIGNALED_ERROR :
			  CAM_SYNC_STATE_SIGNALED_SUCCESS,
	};

	memcpy(event.u.data, &header, sizeof(header));
	memcpy(event.u.data + sizeof(header), payload,
	       sizeof_field(struct cam_sync_payload, data));
	v4l2_event_queue_fh(handle->fh, &event);
}

static void cam_sync_signaled(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct cam_sync_handle *handle = container_of(cb, typeof(*handle),
						      signaled);
	struct cam_sync_payload *payload, *next;
	unsigned long flags;

	spin_lock_irqsave(&handle->payload_lock, flags);
	handle->status = fence->error ?: 1;
	if (handle->has_inline_payload) {
		cam_sync_event(handle, handle->inline_payload);
		handle->has_inline_payload = false;
	}
	list_for_each_entry_safe(payload, next, &handle->payload_list, node) {
		cam_sync_event(handle, payload->data);
		list_del(&payload->node);
		kfree(payload);
	}
	spin_unlock_irqrestore(&handle->payload_lock, flags);
}

static void cam_sync_free(struct cam_sync_handle *handle)
{
	dma_fence_put(handle->fence);
	kfree_rcu(handle, rcu);
}

static struct cam_sync_handle *
cam_sync_lookup(struct cam_sync_session *session, int id)
{
	struct cam_sync_handle *handle;

	handle = xa_load(&session->handles, id);
	return handle && !handle->retired ? handle : NULL;
}

static int cam_sync_insert(struct cam_sync_session *session,
			   struct dma_fence *fence)
{
	struct cam_sync_handle *handle;
	unsigned long index;
	u32 id;
	int ret;

	/* A destroyed array holds its children until they all complete. */
	xa_for_each_marked(&session->handles, index, handle, CAM_SYNC_RETIRED) {
		if (dma_fence_is_signaled(handle->fence)) {
			xa_erase(&session->handles, index);
			cam_sync_free(handle);
		}
	}

	handle = kzalloc_obj(*handle, GFP_KERNEL_ACCOUNT);
	if (!handle)
		return -ENOMEM;

	ret = xa_alloc(&session->handles, &id, XA_ZERO_ENTRY,
		       XA_LIMIT(1, CAM_SYNC_MAX_OBJS - 1), GFP_KERNEL_ACCOUNT);
	if (ret) {
		kfree(handle);
		return ret == -EBUSY ? -ENOMEM : ret;
	}

	handle->id = id;
	handle->fence = dma_fence_get(fence);
	handle->fh = &session->fh;
	INIT_LIST_HEAD(&handle->payload_list);
	spin_lock_init(&handle->payload_lock);

	if (dma_fence_add_callback(fence, &handle->signaled, cam_sync_signaled))
		handle->status = dma_fence_get_status(fence);

	xa_store(&session->handles, id, handle, GFP_KERNEL_ACCOUNT);

	return id;
}

static struct dma_fence *cam_sync_fence_get(int id, bool output)
{
	struct cam_sync_session *session;
	struct cam_sync_handle *handle;
	struct dma_fence *fence;

	if (id <= 0)
		return ERR_PTR(-EINVAL);

	guard(rcu)();
	session = rcu_dereference(cam_sync_active);
	if (!session)
		return ERR_PTR(-ENODEV);
	if (session->tgid != task_tgid(current))
		return ERR_PTR(-EACCES);

	handle = xa_load(&session->handles, id);
	if (!handle || READ_ONCE(handle->retired))
		return ERR_PTR(-EINVAL);

	fence = dma_fence_get_rcu(handle->fence);
	if (!fence)
		return ERR_PTR(-EINVAL);
	if (READ_ONCE(handle->retired) ||
	    (output && dma_fence_is_array(fence))) {
		dma_fence_put(fence);
		return ERR_PTR(-EINVAL);
	}
	if (output && dma_fence_is_signaled(fence)) {
		dma_fence_put(fence);
		return ERR_PTR(-EALREADY);
	}

	return fence;
}

struct dma_fence *cam_sync_input_fence_get(int id)
{
	return cam_sync_fence_get(id, false);
}

struct dma_fence *cam_sync_output_fence_get(int id)
{
	return cam_sync_fence_get(id, true);
}

int cam_sync_fence_signal(struct dma_fence *fence, int error)
{
	unsigned long flags;
	int ret = -EALREADY;

	dma_fence_lock_irqsave(fence, flags);
	if (!dma_fence_is_signaled_locked(fence)) {
		if (error)
			dma_fence_set_error(fence, error);
		dma_fence_signal_locked(fence);
		ret = 0;
	}
	dma_fence_unlock_irqrestore(fence, flags);

	return ret;
}

static void cam_sync_drop_events(struct cam_sync_handle *handle)
{
	struct cam_sync_payload *payload, *next;
	unsigned long flags;

	dma_fence_remove_callback(handle->fence, &handle->signaled);
	spin_lock_irqsave(&handle->payload_lock, flags);
	handle->has_inline_payload = false;
	list_for_each_entry_safe(payload, next, &handle->payload_list, node) {
		list_del(&payload->node);
		kfree(payload);
	}
	spin_unlock_irqrestore(&handle->payload_lock, flags);
}

static int cam_sync_remove(struct cam_sync_session *session, int id)
{
	struct cam_sync_handle *handle = cam_sync_lookup(session, id);

	if (!handle)
		return -EINVAL;

	cam_sync_drop_events(handle);
	if (dma_fence_is_array(handle->fence) &&
	    !dma_fence_is_signaled(handle->fence)) {
		WRITE_ONCE(handle->retired, true);
		xa_set_mark(&session->handles, id, CAM_SYNC_RETIRED);
		return 0;
	}
	xa_erase(&session->handles, id);

	/* Release any waiter or fence array holding this fence alive. */
	if (!dma_fence_is_array(handle->fence))
		cam_sync_fence_signal(handle->fence, -ECANCELED);

	cam_sync_free(handle);

	return 0;
}

static int cam_sync_create(struct cam_sync_session *session)
{
	struct dma_fence *fence;
	int id;

	fence = kzalloc_obj(*fence, GFP_KERNEL_ACCOUNT);
	if (!fence)
		return -ENOMEM;

	dma_fence_init(fence, &cam_sync_fence_ops, NULL,
		       dma_fence_context_alloc(1), 1);
	id = cam_sync_insert(session, fence);
	dma_fence_put(fence);

	return id;
}

static int cam_sync_merge(struct cam_sync_session *session,
			  const struct cam_sync_merge *merge)
{
	DECLARE_BITMAP(seen, CAM_SYNC_MAX_OBJS) = { 0 };
	int stack_ids[16];
	struct dma_fence_array *array;
	struct dma_fence **fences;
	unsigned int i = 0;
	int *ids = stack_ids;
	int ret = -EINVAL;

	if (merge->num_objs < 2 || merge->num_objs >= CAM_SYNC_MAX_OBJS)
		return -EINVAL;

	if (merge->num_objs <= ARRAY_SIZE(stack_ids)) {
		if (copy_from_user(stack_ids, u64_to_user_ptr(merge->sync_objs),
				   merge->num_objs * sizeof(*stack_ids)))
			return -EFAULT;
	} else {
		ids = memdup_array_user(u64_to_user_ptr(merge->sync_objs),
					merge->num_objs, sizeof(*ids));
		if (IS_ERR(ids))
			return PTR_ERR(ids);
	}
	fences = kmalloc_array(merge->num_objs, sizeof(*fences), GFP_KERNEL);
	if (!fences) {
		ret = -ENOMEM;
		goto free_ids;
	}

	for (; i < merge->num_objs; i++) {
		struct cam_sync_handle *handle;
		int id = ids[i];

		if (id <= 0 || id >= CAM_SYNC_MAX_OBJS ||
		    test_and_set_bit(id, seen))
			goto free_fences;

		handle = cam_sync_lookup(session, id);
		if (!handle || dma_fence_is_array(handle->fence))
			goto free_fences;
		fences[i] = dma_fence_get(handle->fence);
	}

	array = dma_fence_array_create(merge->num_objs, fences,
				       dma_fence_context_alloc(1), 1);
	if (!array) {
		ret = -ENOMEM;
		goto free_fences;
	}
	ret = cam_sync_insert(session, &array->base);
	dma_fence_put(&array->base);
	goto free_ids;

free_fences:
	while (i)
		dma_fence_put(fences[--i]);
	kfree(fences);
free_ids:
	if (ids != stack_ids)
		kfree(ids);

	return ret;
}

static int cam_sync_payload(struct cam_sync_handle *handle, const u64 *data,
			    bool add)
{
	struct cam_sync_payload *payload = NULL;
	struct cam_sync_payload *entry;
	unsigned long flags;
	int ret = 0;

retry:
	spin_lock_irqsave(&handle->payload_lock, flags);
	if (add && handle->status) {
		cam_sync_event(handle, data);
		goto unlock;
	}

	if (handle->has_inline_payload &&
	    !memcmp(handle->inline_payload, data, sizeof(handle->inline_payload))) {
		if (add)
			ret = -EALREADY;
		else
			handle->has_inline_payload = false;
		goto unlock;
	}

	list_for_each_entry(entry, &handle->payload_list, node) {
		if (memcmp(entry->data, data, sizeof(entry->data)))
			continue;
		if (add) {
			ret = -EALREADY;
		} else {
			list_del(&entry->node);
			kfree(entry);
		}
		goto unlock;
	}

	if (add) {
		if (!handle->has_inline_payload) {
			memcpy(handle->inline_payload, data,
			       sizeof(handle->inline_payload));
			handle->has_inline_payload = true;
		} else if (payload) {
			list_add_tail(&payload->node, &handle->payload_list);
			payload = NULL;
		} else {
			spin_unlock_irqrestore(&handle->payload_lock, flags);
			payload = kmalloc_obj(*payload, GFP_KERNEL_ACCOUNT);
			if (!payload)
				return -ENOMEM;
			memcpy(payload->data, data, sizeof(payload->data));
			goto retry;
		}
	}

unlock:
	spin_unlock_irqrestore(&handle->payload_lock, flags);
	kfree(payload);

	return ret;
}

static int cam_sync_wait(struct cam_sync_session *session,
			 const struct cam_sync_wait *wait)
{
	struct cam_sync_handle *handle;
	struct dma_fence *fence;
	unsigned long timeout;
	long ret;

	if (wait->sync_obj <= 0)
		return -EINVAL;

	scoped_guard(rcu) {
		handle = xa_load(&session->handles, wait->sync_obj);
		if (!handle || READ_ONCE(handle->retired))
			return -EINVAL;
		fence = dma_fence_get_rcu(handle->fence);
		if (!fence)
			return -EINVAL;
		if (READ_ONCE(handle->retired)) {
			dma_fence_put(fence);
			return -EINVAL;
		}
	}

	timeout = msecs_to_jiffies(min_t(u64, wait->timeout_ms, UINT_MAX));
	ret = dma_fence_wait_timeout(fence, true, timeout);
	if (ret > 0)
		ret = dma_fence_get_status(fence) == 1 ? 0 : -EINVAL;
	else if (!ret)
		ret = -ETIMEDOUT;
	dma_fence_put(fence);

	return ret;
}

static long cam_sync_ioctl(struct file *file, void *priv, bool valid_prio,
			   unsigned int cmd, void *arg)
{
	static const size_t sizes[] = {
		[CAM_SYNC_CREATE] = sizeof(struct cam_sync_info),
		[CAM_SYNC_DESTROY] = sizeof(struct cam_sync_info),
		[CAM_SYNC_SIGNAL] = sizeof(struct cam_sync_signal),
		[CAM_SYNC_MERGE] = sizeof(struct cam_sync_merge),
		[CAM_SYNC_REGISTER_PAYLOAD] =
			sizeof(struct cam_sync_userpayload_info),
		[CAM_SYNC_DEREGISTER_PAYLOAD] =
			sizeof(struct cam_sync_userpayload_info),
		[CAM_SYNC_WAIT] = sizeof(struct cam_sync_wait),
	};
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct cam_sync_session *session = container_of(fh, typeof(*session),
							fh);
	struct cam_private_ioctl_arg *ctrl = arg;
	struct cam_sync_handle *handle;
	void __user *user;
	union {
		struct cam_sync_info info;
		struct cam_sync_signal signal;
		struct cam_sync_merge merge;
		struct cam_sync_userpayload_info payload;
		struct cam_sync_wait wait;
	} data;
	int ret = -EINVAL;

	if (cmd != CAM_PRIVATE_IOCTL_CMD)
		return -ENOTTY;

	user = u64_to_user_ptr(ctrl->ioctl_ptr);
	if (ctrl->id >= ARRAY_SIZE(sizes) || ctrl->size != sizes[ctrl->id] ||
	    !user)
		return -EINVAL;
	if (copy_from_user(&data, user, ctrl->size))
		return -EFAULT;

	if (ctrl->id == CAM_SYNC_WAIT) {
		ctrl->result = cam_sync_wait(session, &data.wait);
		return 0;
	}

	mutex_lock(&session->mutex);
	switch (ctrl->id) {
	case CAM_SYNC_CREATE:
		ret = cam_sync_create(session);
		data.info.sync_obj = ret;
		break;
	case CAM_SYNC_DESTROY:
		ret = cam_sync_remove(session, data.info.sync_obj);
		goto unlock;
	case CAM_SYNC_SIGNAL:
		handle = cam_sync_lookup(session, data.signal.sync_obj);
		if (!handle || dma_fence_is_array(handle->fence))
			goto unlock;
		if (data.signal.sync_state == CAM_SYNC_STATE_SIGNALED_SUCCESS)
			ret = cam_sync_fence_signal(handle->fence, 0);
		else if (data.signal.sync_state == CAM_SYNC_STATE_SIGNALED_ERROR)
			ret = cam_sync_fence_signal(handle->fence, -EIO);
		goto unlock;
	case CAM_SYNC_MERGE:
		ret = cam_sync_merge(session, &data.merge);
		data.merge.merged = ret;
		break;
	case CAM_SYNC_REGISTER_PAYLOAD:
	case CAM_SYNC_DEREGISTER_PAYLOAD:
		handle = cam_sync_lookup(session, data.payload.sync_obj);
		if (handle)
			ret = cam_sync_payload(handle, data.payload.payload,
					       ctrl->id == CAM_SYNC_REGISTER_PAYLOAD);
		goto unlock;
	}

	if (ret > 0) {
		if (copy_to_user(user, &data, ctrl->size)) {
			cam_sync_remove(session, ret);
			ret = -EFAULT;
		} else {
			ret = 0;
		}
	}
unlock:
	mutex_unlock(&session->mutex);

	return ret;
}

static int cam_sync_open(struct file *file)
{
	struct cam_sync_session *session;

	guard(mutex)(&cam_sync_session_lock);
	if (rcu_dereference_protected(cam_sync_active,
				      lockdep_is_held(&cam_sync_session_lock)))
		return -EALREADY;

	session = kzalloc_obj(*session);
	if (!session)
		return -ENOMEM;

	xa_init_flags(&session->handles, XA_FLAGS_ALLOC1);
	mutex_init(&session->mutex);
	v4l2_fh_init(&session->fh, video_devdata(file));
	v4l2_fh_add(&session->fh, file);
	session->tgid = get_task_pid(current, PIDTYPE_TGID);
	rcu_assign_pointer(cam_sync_active, session);

	return 0;
}

static int cam_sync_release(struct file *file)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct cam_sync_session *session = container_of(fh, typeof(*session),
							fh);
	struct cam_sync_handle *handle;
	unsigned long id;

	guard(mutex)(&cam_sync_session_lock);
	rcu_assign_pointer(cam_sync_active, NULL);
	synchronize_rcu();
	xa_for_each(&session->handles, id, handle) {
		xa_erase(&session->handles, id);
		if (!handle->retired)
			cam_sync_drop_events(handle);
		if (!dma_fence_is_array(handle->fence))
			cam_sync_fence_signal(handle->fence, -ECANCELED);
		cam_sync_free(handle);
	}
	xa_destroy(&session->handles);
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	put_pid(session->tgid);
	kfree(session);

	return 0;
}

static int cam_sync_subscribe(struct v4l2_fh *fh,
			      const struct v4l2_event_subscription *sub)
{
	if (sub->type != CAM_SYNC_V4L_EVENT ||
	    sub->id != CAM_SYNC_V4L_EVENT_ID_CB_TRIG)
		return -EINVAL;
	return v4l2_event_subscribe(fh, sub, CAM_SYNC_MAX_EVENTS, NULL);
}

static __poll_t cam_sync_poll(struct file *file, struct poll_table_struct *wait)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);

	poll_wait(file, &fh->wait, wait);

	return v4l2_event_pending(fh) ? EPOLLPRI : 0;
}

static const struct v4l2_ioctl_ops cam_sync_ioctl_ops = {
	.vidioc_subscribe_event = cam_sync_subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_default = cam_sync_ioctl,
};

static const struct v4l2_file_operations cam_sync_fops = {
	.owner = THIS_MODULE,
	.open = cam_sync_open,
	.release = cam_sync_release,
	.poll = cam_sync_poll,
	.unlocked_ioctl = video_ioctl2,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = video_ioctl2,
#endif
};

static int __init cam_sync_init(void)
{
	struct video_device *video;
	struct device *dev;
	int ret;

	dev = root_device_register(CAM_SYNC_DEVICE_NAME);
	if (IS_ERR(dev))
		return PTR_ERR(dev);

	strscpy(cam_sync_media.driver_name, CAM_SYNC_DEVICE_NAME);
	strscpy(cam_sync_media.model, CAM_SYNC_DEVICE_NAME);
	cam_sync_media.dev = dev;
	media_device_init(&cam_sync_media);
	strscpy(cam_sync_v4l2.name, CAM_SYNC_DEVICE_NAME);
	cam_sync_v4l2.mdev = &cam_sync_media;
	ret = v4l2_device_register(dev, &cam_sync_v4l2);
	if (ret)
		goto cleanup_media;

	video = video_device_alloc();
	if (!video) {
		ret = -ENOMEM;
		goto unregister_v4l2;
	}
	strscpy(video->name, CAM_SYNC_DEVICE_NAME);
	video->release = video_device_release;
	video->device_caps = V4L2_CAP_IO_MC;
	video->v4l2_dev = &cam_sync_v4l2;
	video->fops = &cam_sync_fops;
	video->ioctl_ops = &cam_sync_ioctl_ops;
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(video);
		goto unregister_v4l2;
	}

	/* CamX opens the V4L2 node by its legacy media entity name. */
	video->entity.name = video_device_node_name(video);
	video->entity.function = MEDIA_ENT_F_OLD_BASE;
	ret = media_device_register(&cam_sync_media);
	if (ret)
		goto unregister_video;

	return 0;

unregister_video:
	video_unregister_device(video);
unregister_v4l2:
	v4l2_device_unregister(&cam_sync_v4l2);
cleanup_media:
	media_device_cleanup(&cam_sync_media);
	root_device_unregister(dev);

	return ret;
}
device_initcall(cam_sync_init);
