// SPDX-License-Identifier: GPL-2.0-only

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mc.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "../cam-req-mgr-mem.h"
#include "../cam-sync.h"
#include "camss-camx-priv.h"
#include "camss.h"
#include "camss-vfe-17x.h"

#define CAM_IFE_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 2)
#define CAMX_IFE_RDI_PLANE(n)	(VFE_175_CAMIF_MAX_PLANES + (n))
#define CAMX_IFE_FRAME_PLANES	CAMX_IFE_RDI_PLANE(VFE_LINE_PIX)

struct camx_ife_capture {
	struct camss_buffer buffer;
	struct camx_ife_frame *frame;
};

enum camx_ife_rdi_state {
	CAMX_RDI_ARMED,
	CAMX_RDI_BUBBLED,
	CAMX_RDI_QUIESCE,
};

struct camx_ife_frame {
	struct camx_ife_capture captures[VFE_LINE_NUM_MAX];
	struct camx_ife_capture peer_capture;
	struct work_struct finish;
	struct camss_camx_ife *ife;
	struct cam_crm_buffer *memory[CAMX_IFE_FRAME_PLANES];
	struct cam_crm_dma_view dma[CAMX_IFE_FRAME_PLANES];
	struct vfe_175_plane_layout planes[CAMX_IFE_FRAME_PLANES];
	dma_addr_t addresses[CAMX_IFE_FRAME_PLANES];
	u32 offsets[CAMX_IFE_FRAME_PLANES];
	u32 spans[CAMX_IFE_FRAME_PLANES];
	unsigned long mapped_planes;
	unsigned long paths;
	struct camx_ife_iq *iq;
	struct camx_ife_iq *peer_iq;
	struct camx_ife_stripes *stripes;
	struct dma_fence *fences[CAMX_IFE_MAX_OUTPUTS];
	unsigned int num_fences;
	u64 request_id;
	atomic_t remaining;
	int error;
	bool saw_sof;
	bool bubble;
	s32 link;
	enum camx_ife_rdi_state rdi_state;
	struct camx_ife_sof rdi_sof;
	u32 rdi_updated;
	u32 rdi_done;
	u8 rdi_sofs;
};

struct camx_ife_acquire {
	struct cam_isp_in_port_info in;
	struct cam_isp_out_port_info aux[CAMX_IFE_MAX_AUX_PORTS];
	struct camx_ife_rdi rdi[VFE_LINE_PIX];
	unsigned long paths;
	unsigned int num_aux;
};

const struct camx_ife_stats_port *camss_camx_ife_stats_port(u32 resource)
{
	static const struct camx_ife_stats_port ports[VFE_175_STATS_COUNT] = {
		{ 0x48000, BIT(0), CAM_FORMAT_PLAIN64 }, /* HDR Bayer exposure. */
		{ 0x01800, BIT(1), CAM_FORMAT_PLAIN64 }, /* HDR Bayer histogram. */
		{ 0x48000, BIT(8), CAM_FORMAT_PLAIN64 }, /* Tintless Bayer grid. */
		{ 0x02d10, BIT(2), CAM_FORMAT_PLAIN64 }, /* Bayer focus. */
		{ 0x151800, BIT(3), CAM_FORMAT_PLAIN64 }, /* White balance grid. */
		{ 0x08000, BIT(4), CAM_FORMAT_PLAIN64 }, /* Bayer histogram. */
		{ 0x10000, BIT(5), CAM_FORMAT_PLAIN16_16 }, /* Row sum. */
		{ 0x06180, BIT(6), CAM_FORMAT_PLAIN64 }, /* Column sum. */
		{ 0x01000, BIT(7), CAM_FORMAT_PLAIN16_16 }, /* Intensity histogram. */
	};
	u32 index = resource - CAM_ISP_IFE_OUT_RES_STATS_HDR_BE;

	return index < ARRAY_SIZE(ports) ? &ports[index] : NULL;
}

DEFINE_FREE(camx_ife_iq, struct camx_ife_iq *, camss_camx_free_ife_iq(_T))

static void camx_ife_sync_frame(const struct camx_ife_frame *frame, bool for_device)
{
	struct sg_table *synced[CAMX_IFE_FRAME_PLANES];
	unsigned int i, j, count = 0;

	for_each_set_bit(i, &frame->mapped_planes, ARRAY_SIZE(frame->dma)) {
		const struct cam_crm_dma_view *dma = &frame->dma[i];

		for (j = 0; j < count; j++)
			if (synced[j] == dma->sgt)
				break;
		if (j != count)
			continue;

		synced[count++] = dma->sgt;
		if (for_device)
			dma_sync_sgtable_for_device(dma->dev, dma->sgt, dma->direction);
		else
			dma_sync_sgtable_for_cpu(dma->dev, dma->sgt, dma->direction);
	}
}

static void camx_ife_frame_put(struct camx_ife_frame *frame)
{
	unsigned int i;

	for (i = 0; i < frame->num_fences; i++)
		dma_fence_put(frame->fences[i]);
	for_each_set_bit(i, &frame->mapped_planes, ARRAY_SIZE(frame->memory))
		cam_crm_mem_put(frame->memory[i]);
	camss_camx_free_ife_iq(frame->iq);
	camss_camx_free_ife_iq(frame->peer_iq);
	kfree(frame->stripes);
	kfree(frame);
}

static void camx_ife_signal_frame(struct camx_ife_frame *frame, int error)
{
	unsigned int i;

	camx_ife_sync_frame(frame, false);
	for (i = 0; i < frame->num_fences; i++)
		cam_sync_fence_signal(frame->fences[i], error);
}

void camss_camx_ife_discard_request(struct camx_ife_frame *frame)
{
	if (!frame)
		return;
	camx_ife_signal_frame(frame, -ECANCELED);
	camx_ife_frame_put(frame);
}

static void camx_ife_recover_rdi(struct camss_camx_ife *ife);

static void camx_ife_rearm(struct work_struct *work)
{
	struct camss_camx_ife *ife = container_of(work, struct camss_camx_ife, rearm);
	struct camss_camx *camx = ife->camx;

	guard(mutex)(&camx->lock);
	if (camx->online && ife->state == CAMX_IFE_STREAMING) {
		if (READ_ONCE(ife->rdi_recovering))
			camx_ife_recover_rdi(ife);
		if (ife->state != CAMX_IFE_STREAMING)
			return;
		if (ife->peer) {
			struct vfe_device *vfe = &ife->camss->vfe[ife->hw_index];

			scoped_guard(spinlock_irqsave, &vfe->output_lock)
				vfe_175_reg_update_paths(vfe, BIT(VFE_LINE_PIX));
		}
		camss_camx_arm_pending(ife);
	}
}

static void camx_ife_finish_frame(struct work_struct *work)
{
	struct camx_ife_frame *frame = container_of(work, struct camx_ife_frame, finish);
	struct camss_camx_ife *ife = frame->ife;
	int error = READ_ONCE(frame->error);
	bool pix = ife->paths & BIT(VFE_LINE_PIX);

	camx_ife_signal_frame(frame, error);
	camx_ife_frame_put(frame);
	if (error || !pix) {
		atomic_dec(&ife->queued_frames);
		if (!pix)
			queue_work(system_highpri_wq, &ife->rearm);
	}
}

static void camx_ife_done(struct camss_buffer *buf, enum vb2_buffer_state result)
{
	struct camx_ife_frame *frame = container_of(buf, struct camx_ife_capture, buffer)->frame;
	struct camss_camx_ife *ife = frame->ife;

	if (result != VB2_BUF_STATE_DONE)
		cmpxchg(&frame->error, 0, -ECANCELED);
	if (!atomic_dec_and_test(&frame->remaining))
		return;

	/* Refill after the final writer, without waiting for the fence worker. */
	if (!READ_ONCE(frame->error) && (ife->paths & BIT(VFE_LINE_PIX))) {
		atomic_dec(&ife->queued_frames);
		queue_work(system_highpri_wq, &ife->rearm);
	}
	queue_work(ife->complete_wq, &frame->finish);
}

static void camx_ife_queue_sof(struct camss_camx_ife *ife, const struct camx_ife_sof *sof)
{
	if (kfifo_put(&ife->sof, *sof))
		schedule_work(&ife->report_sof);
}

static void camx_ife_rdi_timestamp(struct camss_camx_ife *ife, struct camx_ife_frame *frame,
				   u64 request_id)
{
	struct camx_ife_sof *sof = &frame->rdi_sof;

	if (!sof->qtimer_ns)
		return;
	sof->request_id = request_id;
	sof->event = CAMX_SOF_TIMESTAMP;
	camx_ife_queue_sof(ife, sof);
	frame->saw_sof = request_id != 0;
	sof->qtimer_ns = 0;
}

/*
 * The retirement IRQ has no buffer ID. Serialize RDI requests and join the
 * register update and write completion of every path in the active attempt.
 */
u32 camss_camx_ife_rdi_irq(struct vfe_device *vfe, u32 sof, u32 updated, u32 done)
{
	struct camss_camx_ife *ife = vfe->camx_rdi;
	struct camx_ife_frame *frame = ife->rdi_frame;
	struct vfe_line *line = container_of(ife->video, struct vfe_line, video_out);
	unsigned long completed;
	unsigned int i;
	u32 other = done & ~ife->paths;

	lockdep_assert_held(&vfe->output_lock);
	if (!frame || frame->rdi_state == CAMX_RDI_QUIESCE)
		return other;

	completed = (done & frame->paths) & ~frame->rdi_done;
	for_each_set_bit(i, &completed, VFE_LINE_PIX)
		vfe->res->hw_ops->vfe_wm_stop(vfe, vfe->line[i].output.wm_idx[0]);
	frame->rdi_updated |= updated & frame->paths;
	frame->rdi_done |= completed;
	if (frame->rdi_state == CAMX_RDI_ARMED && frame->rdi_updated == frame->paths) {
		camx_ife_rdi_timestamp(ife, frame, frame->request_id);
		if (frame->rdi_done == frame->paths) {
			ife->rdi_frame = NULL;
			WRITE_ONCE(ife->rdi_recovering, false);
			return other | frame->paths;
		}
	}

	if (!(sof & BIT(line->id)))
		return other;
	if (++frame->rdi_sofs == 2 && frame->rdi_updated != frame->paths) {
		frame->rdi_state = CAMX_RDI_BUBBLED;
		WRITE_ONCE(ife->rdi_recovering, true);
		camx_ife_rdi_timestamp(ife, frame, 0);
	}
	if (frame->rdi_sofs >= 3 &&
	    (frame->rdi_state == CAMX_RDI_BUBBLED || frame->rdi_sofs >= ife->hfr.period + 2)) {
		frame->rdi_state = CAMX_RDI_QUIESCE;
		WRITE_ONCE(ife->rdi_recovering, true);
		queue_work(system_highpri_wq, &ife->rearm);
	}

	return other;
}

static void camx_ife_report_sof(struct work_struct *work)
{
	struct camss_camx_ife *ife = container_of(work, struct camss_camx_ife, report_sof);
	struct camss_camx *camx = ife->camx;
	struct camx_ife_sof sof;

	guard(mutex)(&camx->lock);
	while (camx->online && ife->state == CAMX_IFE_STREAMING && kfifo_get(&ife->sof, &sof))
		camss_camx_request_sof(ife, &sof);
}

void camss_camx_ife_capture_sof(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct camss_camx_ife *ife;
	struct camx_ife_sof sof = {};
	unsigned int i, j;

	guard(spinlock_irqsave)(&vfe->output_lock);
	ife = line->camx_ife;
	if (!ife || line->output.state != VFE_OUTPUT_ON)
		return;

	sof.sequence = ife->sof_sequence + 1;
	WRITE_ONCE(ife->sof_sequence, sof.sequence);
	if (ife->hfr.period && sof.sequence == READ_ONCE(ife->hfr_boundary))
		queue_work(system_highpri_wq, &ife->rearm);
	sof.qtimer_ns = camss_csid_gen2_sof_ns(&ife->camss->csid[ife->hw_index], line->id);
	sof.boot_ns = ktime_get_boottime_ns();
	if (!sof.qtimer_ns)
		return;
	if (ife->peer_sof_request) {
		sof.request_id = ife->peer_sof_request;
		ife->peer_sof_request = 0;
		goto report;
	}
	for_each_set_bit(i, &ife->paths, VFE_LINE_NUM_MAX) {
		struct vfe_output *output = &vfe->line[i].output;

		for (j = 0; j < ARRAY_SIZE(output->buf); j++) {
			struct camss_buffer *buf = output->buf[j];
			struct camx_ife_frame *frame;

			if (!buf || buf->done != camx_ife_done)
				continue;
			frame = container_of(buf, struct camx_ife_capture, buffer)->frame;
			if (frame->saw_sof || frame->rdi_state != CAMX_RDI_ARMED)
				continue;
			if (vfe->camx_rdi && frame->rdi_updated != frame->paths) {
				frame->rdi_sof = sof;
				sof.event = CAMX_SOF_TICK;
				goto report;
			}
			frame->saw_sof = true;
			sof.request_id = frame->request_id;
			goto report;
		}
	}
report:
	camx_ife_queue_sof(ife, &sof);
}

static void camx_ife_sof_irq(struct camss_camx_ife *ife, struct vfe_line *line, bool enable)
{
	struct vfe_device *vfe = to_vfe(line);

	guard(spinlock_irqsave)(&vfe->output_lock);
	line->camx_ife = enable ? ife : NULL;
	if (enable) {
		if (!(ife->paths & BIT(VFE_LINE_PIX)))
			vfe->camx_rdi = ife;
	} else {
		ife->peer_sof_request = 0;
		if (ife->rdi_frame)
			ife->rdi_frame->rdi_state = CAMX_RDI_QUIESCE;
	}
	vfe_175_sof_irq(line, enable);
}

static void camx_ife_write_camif(struct vfe_line *line, const struct camx_ife_frame *frame,
				 const struct vfe_175_stripe *stripes, unsigned long sync_mask)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned int i;

	guard(spinlock_irqsave)(&vfe->output_lock);
	memcpy(line->camif_planes, frame->planes, sizeof(line->camif_planes));
	for (i = 0; i < line->num_aux; i++)
		line->aux[i].plane = frame->planes[i + ARRAY_SIZE(line->camif_planes)];
	if (stripes) {
		memcpy(line->camx_stripes, stripes, sizeof(line->camx_stripes));
		line->camx_sync_mask = sync_mask;
	}
}

static void camx_ife_queue_frame(struct camss_camx_ife *ife, struct camx_ife_frame *frame)
{
	struct vfe_device *vfe = &ife->camss->vfe[ife->hw_index];
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct camss_buffer *buffers[VFE_LINE_NUM_MAX];
	struct camss_buffer *left = &frame->captures[VFE_LINE_PIX].buffer;
	struct camss_buffer *right = &frame->peer_capture.buffer;
	unsigned long shared = left->write_mask & right->write_mask;
	unsigned long paths = frame->paths;
	unsigned long update = 0;
	bool right_active = right->write_mask;
	unsigned int i;

	if ((paths & BIT(VFE_LINE_PIX)) && vfe_175_camif_has_chroma(line))
		camx_ife_write_camif(line, frame, frame->stripes ? frame->stripes->path[0] : NULL,
				     shared);
	if (ife->paths & BIT(VFE_LINE_PIX))
		camss_camx_apply_ife_iq(line, frame->iq);
	frame->ife = ife;
	atomic_set(&frame->remaining, hweight_long(paths) + right_active);
	atomic_inc(&ife->queued_frames);
	if (ife->hfr.period) {
		u32 sequence = ife->state == CAMX_IFE_STREAMING ? READ_ONCE(ife->sof_sequence) : 0;

		/* Keep first-frame writers in the same group as the batched writers. */
		WRITE_ONCE(ife->hfr_boundary, sequence + ife->hfr.period + 1);
	}
	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX)
		buffers[i] = &frame->captures[i].buffer;
	if (ife->peer) {
		struct vfe_device *peer = &ife->camss->vfe[ife->peer->hw_index];
		struct vfe_line *peer_line = &peer->line[VFE_LINE_PIX];

		camss_camx_apply_ife_iq(peer_line, frame->peer_iq);
		if (right_active) {
			if (!paths) {
				scoped_guard(spinlock_irqsave, &vfe->output_lock)
					ife->peer_sof_request = frame->request_id;
			}
			camx_ife_write_camif(peer_line, frame, frame->stripes->path[1], shared);
			vfe_queue_buffer_v2(&peer_line->video_out, right);
		}
		if (!(paths & BIT(VFE_LINE_PIX)) && ife->state == CAMX_IFE_STREAMING)
			update = BIT(VFE_LINE_PIX);
	}
	guard(spinlock_irqsave)(&vfe->output_lock);
	if (!(ife->paths & BIT(VFE_LINE_PIX)))
		ife->rdi_frame = frame;
	vfe_queue_camx_frame(vfe, buffers, paths, update);
}

bool camss_camx_ife_can_arm_request(const struct camss_camx_ife *ife)
{
	unsigned int limit = (!ife->peer && !ife->hfr.period && hweight_long(ife->paths) == 1 &&
			      ife->out.res_type == CAM_ISP_IFE_OUT_RES_RAW_DUMP) ?
			     CAMSS_INIT_BUF_COUNT : 1;

	lockdep_assert_held(&ife->camx->lock);
	if (ife->hfr.period && (s32)(READ_ONCE(ife->sof_sequence) - READ_ONCE(ife->hfr_boundary)) < 0)
		return false;
	return ife->state == CAMX_IFE_STREAMING && atomic_read(&ife->queued_frames) < limit;
}

int camss_camx_ife_check_frame(const struct camss_camx_ife *ife,
			       const struct camx_ife_frame *frame)
{
	const struct vfe_device *vfe = &ife->camss->vfe[ife->hw_index];
	unsigned int i;

	lockdep_assert_held(&ife->camx->lock);
	if (!ife->video)
		return -ENOLINK;
	for_each_set_bit(i, &frame->paths, VFE_LINE_PIX)
		if (frame->planes[CAMX_IFE_RDI_PLANE(i)].size < vfe->line[i].camx_rdi_payload)
			return -ERANGE;

	return 0;
}

void camss_camx_ife_arm_request(struct camss_camx_ife *ife,
				struct camx_ife_frame *frame, s32 link, bool bubble)
{
	lockdep_assert_held(&ife->camx->lock);
	frame->link = link;
	frame->bubble = bubble;
	camx_ife_queue_frame(ife, frame);
}

void camss_camx_ife_cancel_rdi(struct camss_camx_ife *ife, s32 link)
{
	struct camx_ife_frame *frame;
	struct vfe_device *vfe;

	if (!ife || ife->state != CAMX_IFE_STREAMING || (ife->paths & BIT(VFE_LINE_PIX)))
		return;
	lockdep_assert_held(&ife->camx->lock);
	vfe = &ife->camss->vfe[ife->hw_index];
	guard(spinlock_irqsave)(&vfe->output_lock);
	frame = ife->rdi_frame;
	if (!frame || frame->link != link)
		return;
	frame->error = -ECANCELED;
	frame->rdi_state = CAMX_RDI_QUIESCE;
	WRITE_ONCE(ife->rdi_recovering, true);
	queue_work(system_highpri_wq, &ife->rearm);
}

static int camx_ife_map_output(struct cam_crm_memory *mem, const struct camx_ife_output *out,
			      unsigned int first, bool ubwc, struct camx_ife_frame *frame)
{
	struct dma_fence *fence;
	unsigned int i;

	for (i = 0; i < out->num_planes; i++) {
		const struct camx_ife_buffer_plane *plane = &out->planes[i];
		unsigned int index = first + i;
		struct cam_crm_dma_view *dma = &frame->dma[index];
		unsigned int j;
		u32 span;
		int ret;

		if (check_mul_overflow(plane->length, (u32)out->frames, &span))
			return -ERANGE;
		if (out->frames > 1 && !IS_ALIGNED(plane->length, ubwc ? SZ_4K : 16))
			return -ERANGE;
		ret = cam_crm_mem_get_output(mem, plane->handle, CAM_CRM_DMA_TOKEN,
					     plane->offset, span, &frame->memory[index], dma);
		if (ret)
			return ret;
		__set_bit(index, &frame->mapped_planes);
		if (!IS_ALIGNED(dma->iova, ubwc ? SZ_4K : 16) || dma->iova > U32_MAX ||
		    span - 1 > U32_MAX - dma->iova)
			return -ERANGE;
		for_each_set_bit(j, &frame->mapped_planes, index) {
			u32 offset = frame->offsets[j];

			if (frame->dma[j].dmabuf == dma->dmabuf &&
			    (u64)offset + frame->spans[j] > plane->offset &&
			    (u64)plane->offset + span > offset)
				return -EINVAL;
		}
		frame->offsets[index] = plane->offset;
		frame->spans[index] = span;
		frame->addresses[index] = dma->iova;
		frame->planes[index].stride = plane->stride;
		frame->planes[index].size = plane->length;
	}

	fence = cam_sync_output_fence_get(out->fence);
	if (IS_ERR(fence))
		return PTR_ERR(fence);
	frame->fences[frame->num_fences++] = fence;

	return 0;
}

static struct camx_ife_frame *camx_ife_get_frame(struct cam_crm_memory *mem,
						 const struct camss_camx_ife *ife,
						 const struct camx_ife_config *config)
{
	unsigned int num_planes = ife->video->active_fmt.fmt.pix_mp.num_planes;
	bool ubwc = camss_camx_ubwc_format(ife->out.format);
	unsigned long batch_mask = 0;
	struct camx_ife_frame *frame;
	unsigned int i, first = 0;
	int ret;

	frame = kzalloc_obj(*frame, GFP_KERNEL_ACCOUNT);
	if (!frame)
		return ERR_PTR(-ENOMEM);
	for (i = 0; (ife->paths & BIT(VFE_LINE_PIX)) && i <= ife->num_aux; i++) {
		if (i) {
			const struct cam_isp_out_port_info *port = &ife->aux[i - 1];

			num_planes = port->res_type == CAM_ISP_IFE_OUT_RES_FD &&
				     port->format != CAM_FORMAT_Y_ONLY ? 2 : 1;
		}
		if (config->outputs[i].num_planes) {
			ret = camx_ife_map_output(mem, &config->outputs[i], first, ubwc && !i, frame);
			if (ret)
				goto put_frame;
			if (config->outputs[i].frames > 1)
				batch_mask |= GENMASK(first + num_planes - 1, first);
		}
		first += num_planes;
	}
	if (frame->mapped_planes) {
		struct camss_buffer *buf = &frame->captures[VFE_LINE_PIX].buffer;

		buf->extended_addr = frame->addresses;
		buf->stats_mask = config->stats_mask;
		buf->write_mask = frame->mapped_planes;
		buf->hfr_period = config->hfr.period;
		buf->batch_mask = batch_mask;
		frame->paths |= BIT(VFE_LINE_PIX);
		if (config->stripes) {
			struct camss_buffer *peer = &frame->peer_capture.buffer;

			for_each_set_bit(i, &frame->mapped_planes, VFE_175_CAMIF_MAX_PLANES) {
				if (!config->stripes->path[0][i].width)
					__clear_bit(i, &buf->write_mask);
				if (config->stripes->path[1][i].width)
					__set_bit(i, &peer->write_mask);
			}
			if (!buf->write_mask)
				frame->paths &= ~BIT(VFE_LINE_PIX);
			buf->stats_mask = config->stripes->stats_mask[0];
			peer->extended_addr = frame->addresses;
			peer->stats_mask = config->stripes->stats_mask[1];
			peer->hfr_period = config->hfr.period;
			peer->batch_mask = batch_mask;
			peer->done = camx_ife_done;
			frame->peer_capture.frame = frame;
		}
	}
	for_each_set_bit(i, &ife->paths, VFE_LINE_PIX) {
		const struct camx_ife_output *port = &config->outputs[CAMX_IFE_RDI_OUTPUT(i)];
		unsigned int plane = CAMX_IFE_RDI_PLANE(i);
		struct camss_buffer *buf = &frame->captures[i].buffer;

		if (!port->num_planes)
			continue;
		ret = camx_ife_map_output(mem, port, plane, false, frame);
		if (ret)
			goto put_frame;
		buf->extended_addr = &frame->addresses[plane];
		buf->write_mask = BIT(0);
		buf->hfr_period = config->hfr.period;
		buf->batch_mask = port->frames > 1 ? BIT(0) : 0;
		if (buf->hfr_period)
			buf->frame_inc = port->planes[0].length;
		frame->paths |= BIT(i);
	}
	for_each_set_bit(i, &frame->paths, VFE_LINE_NUM_MAX) {
		frame->captures[i].frame = frame;
		frame->captures[i].buffer.done = camx_ife_done;
	}
	frame->request_id = config->request_id;
	INIT_WORK(&frame->finish, camx_ife_finish_frame);

	/* Prepare all writers before the short window for register update. */
	camx_ife_sync_frame(frame, true);

	return frame;

put_frame:
	camx_ife_frame_put(frame);
	return ERR_PTR(ret);
}

static int camx_ife_query(const struct cam_isp_query_cap_cmd *caps,
			  const struct cam_control *control)
{
	struct cam_query_cap_cmd query;

	if (control->size != sizeof(query))
		return -EINVAL;
	if (copy_from_user(&query, u64_to_user_ptr(control->handle), sizeof(query)))
		return -EFAULT;
	if (query.size != sizeof(*caps) || query.handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;
	if (copy_to_user(u64_to_user_ptr(query.caps_handle), caps, sizeof(*caps)))
		return -EFAULT;

	return 0;
}

static u32 camx_ife_input_width(const struct cam_isp_in_port_info *port)
{
	return port->usage_type == CAM_ISP_RES_USAGE_DUAL ? port->right_stop + 1 : port->left_width;
}

static int camx_ife_validate_camif(const struct camx_ife_acquire *acquire)
{
	const struct cam_isp_in_port_info *port = &acquire->in;
	const struct cam_isp_out_port_info *out = port->data;
	u32 input_width = camx_ife_input_width(port);
	unsigned int i;

	switch (out->res_type) {
	case CAM_ISP_IFE_OUT_RES_RAW_DUMP:
		if (acquire->num_aux || out->format != CAM_FORMAT_PLAIN16_10 ||
		    port->usage_type == CAM_ISP_RES_USAGE_DUAL ||
		    out->width != input_width || out->height != port->height)
			return -EOPNOTSUPP;
		break;
	case CAM_ISP_IFE_OUT_RES_FULL:
	case CAM_ISP_IFE_OUT_RES_FULL_DISP:
		if ((out->format != CAM_FORMAT_NV12 && out->format != CAM_FORMAT_NV21 &&
		     !camss_camx_ubwc_format(out->format)) ||
		    !out->width || !out->height || (out->width | out->height) & 1 ||
		    out->width > min(input_width, 4096U) ||
		    out->height > min(port->height, 4096U))
			return -EOPNOTSUPP;
		break;
	default:
		return -EOPNOTSUPP;
	}
	for (i = 0; i < acquire->num_aux; i++) {
		const struct cam_isp_out_port_info *aux = &acquire->aux[i];
		const struct camx_ife_stats_port *stats = camss_camx_ife_stats_port(aux->res_type);
		unsigned int j;

		for (j = 0; j < i; j++)
			if (aux->res_type == acquire->aux[j].res_type)
				return -EINVAL;
		if (stats) {
			if (aux->format != stats->format || aux->width != stats->bytes || aux->height != 1)
				return -EOPNOTSUPP;
		} else if (aux->res_type == CAM_ISP_IFE_OUT_RES_FD) {
			if ((aux->format != CAM_FORMAT_Y_ONLY && aux->format != CAM_FORMAT_NV12 &&
			     aux->format != CAM_FORMAT_NV21) || !aux->width || !aux->height ||
			    (aux->width | aux->height) & 1 ||
			    aux->width > min(input_width, 1920U) ||
			    aux->height > min(port->height, 1080U))
				return -EOPNOTSUPP;
		} else if (aux->res_type <= out->res_type || aux->res_type > out->res_type + 2 ||
			   aux->format != CAM_FORMAT_PD10 || !aux->width || !aux->height ||
			   (aux->width | aux->height) & 1 || aux->width > min(out->width, 1920U) ||
			   aux->height > min(out->height, 1080U)) {
			return -EOPNOTSUPP;
		}
	}

	return 0;
}

static int camx_ife_add_port(struct camx_ife_acquire *acquire,
			    const struct cam_isp_in_port_info *in,
			    const struct cam_isp_out_port_info *out)
{
	bool image = !in->vc && in->dt == MIPI_CSI2_DT_RAW10 &&
		     in->format == CAM_FORMAT_MIPI_RAW_10;
	int rdi = camss_camx_ife_rdi(out->res_type);

	if (out->reserved || out->secure_mode ||
	    (in->usage_type == CAM_ISP_RES_USAGE_DUAL ? out->split_point > out->width :
							    out->split_point))
		return -EOPNOTSUPP;
	if (rdi >= 0) {
		if (acquire->paths & BIT(rdi))
			return -EINVAL;
		if (in->dt < 0x10 || !out->width || !out->height ||
		    (u64)out->width * out->height > U32_MAX)
			return -EOPNOTSUPP;
		if (out->format == CAM_FORMAT_MIPI_RAW_10) {
			if (!image || out->width != camx_ife_input_width(in) || out->height != in->height)
				return -EOPNOTSUPP;
		} else if (out->format == CAM_FORMAT_PLAIN16_10) {
			if (in->format != CAM_FORMAT_MIPI_RAW_10 || out->width > 8191 ||
			    out->height > 8191 ||
			    (image && (out->width != camx_ife_input_width(in) ||
				       out->height != in->height)))
				return -EOPNOTSUPP;
		} else if (out->format != CAM_FORMAT_PLAIN128) {
			return -EOPNOTSUPP;
		}
		acquire->rdi[rdi] = (struct camx_ife_rdi) {
			.out = *out,
			.filter = { .vc = in->vc, .dt = in->dt },
		};
		if (out->format == CAM_FORMAT_PLAIN16_10) {
			acquire->rdi[rdi].filter.unpack_width = out->width;
			acquire->rdi[rdi].filter.unpack_height = out->height;
		}
		if (!acquire->paths || (image && !(acquire->paths & BIT(VFE_LINE_PIX)))) {
			acquire->in = *in;
			acquire->in.data[0] = *out;
		}
		acquire->paths |= BIT(rdi);
		return 0;
	}
	if (!image)
		return -EOPNOTSUPP;

	switch (out->res_type) {
	case CAM_ISP_IFE_OUT_RES_FULL:
	case CAM_ISP_IFE_OUT_RES_FULL_DISP:
	case CAM_ISP_IFE_OUT_RES_RAW_DUMP:
		if (acquire->paths & BIT(VFE_LINE_PIX))
			return -EOPNOTSUPP;
		acquire->paths |= BIT(VFE_LINE_PIX);
		acquire->in = *in;
		acquire->in.data[0] = *out;
		break;
	default:
		if (acquire->num_aux == ARRAY_SIZE(acquire->aux))
			return -EOPNOTSUPP;
		acquire->aux[acquire->num_aux++] = *out;
		break;
	}

	return 0;
}

static int camx_ife_parse_port(const struct cam_acquire_hw_cmd_v1 *cmd,
			       struct camx_ife_acquire *acquire)
{
	const size_t prefix = offsetof(struct cam_isp_acquire_hw_info, data);
	struct cam_isp_acquire_hw_info info;
	size_t available, remaining;
	unsigned int i;
	u64 address;

	if (cmd->data_size < sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, u64_to_user_ptr(cmd->resource_hdl), prefix))
		return -EFAULT;
	available = cmd->data_size - prefix;
	if (info.input_info_size > available ||
	    info.input_info_offset > available - info.input_info_size ||
	    check_add_overflow(cmd->resource_hdl, prefix + info.input_info_offset, &address))
		return -EINVAL;
	if (info.common_info_version != CAM_ISP_ACQUIRE_COMMON_VER0 ||
	    info.common_info_size || info.common_info_offset || !info.num_inputs ||
	    info.num_inputs > VFE_LINE_NUM_MAX ||
	    info.input_info_version != CAM_ISP_ACQUIRE_INPUT_VER0)
		return -EOPNOTSUPP;

	remaining = info.input_info_size;
	for (i = 0; i < info.num_inputs; i++) {
		const size_t input_prefix = offsetof(struct cam_isp_in_port_info, data);
		struct cam_isp_in_port_info in = {};
		struct cam_isp_out_port_info out;
		unsigned int j;

		if (remaining < sizeof(in))
			return -EINVAL;
		if (copy_from_user(&in, u64_to_user_ptr(address), input_prefix))
			return -EFAULT;
		if (!in.num_out_res || in.num_out_res > CAMX_IFE_MAX_OUTPUTS ||
		    in.res_type < CAM_ISP_IFE_IN_RES_PHY_0 ||
		    in.res_type > CAM_ISP_IFE_IN_RES_PHY_3 ||
		    in.lane_type > CAM_ISP_LANE_TYPE_CPHY || in.vc > 3 || in.dt > 0x3f ||
		    in.usage_type > CAM_ISP_RES_USAGE_DUAL || in.batch_size > 1 || in.dsp_mode)
			return -EOPNOTSUPP;
		if (in.reserved || in.left_start || in.line_start || !in.left_width || !in.height ||
		    in.left_stop != in.left_width - 1 || in.line_stop != in.height - 1)
			return -EINVAL;
		if (in.usage_type == CAM_ISP_RES_USAGE_DUAL &&
		    (in.right_stop >= 8191 || !in.right_start || in.right_start > in.left_width ||
		     in.left_stop >= in.right_stop || !IS_ALIGNED(in.right_start, 2) ||
		     in.right_width != in.right_stop - in.right_start + 1))
			return -EINVAL;
		if (i && (in.res_type != acquire->in.res_type ||
			  in.lane_type != acquire->in.lane_type ||
			  in.lane_num != acquire->in.lane_num ||
			  in.lane_cfg != acquire->in.lane_cfg))
			return -EINVAL;
		if (!i)
			acquire->in = in;
		remaining -= input_prefix;
		if (in.num_out_res > remaining / sizeof(out) ||
		    check_add_overflow(address, input_prefix, &address))
			return -EINVAL;
		for (j = 0; j < in.num_out_res; j++) {
			int ret;

			if (copy_from_user(&out, u64_to_user_ptr(address), sizeof(out)))
				return -EFAULT;
			ret = camx_ife_add_port(acquire, &in, &out);
			if (ret)
				return ret;
			if (check_add_overflow(address, sizeof(out), &address))
				return -EINVAL;
			remaining -= sizeof(out);
		}
	}
	/* CamX reports input storage capacity, including unused tail space. */
	if (!acquire->paths)
		return -EINVAL;
	if (acquire->paths & BIT(VFE_LINE_PIX))
		return camx_ife_validate_camif(acquire);

	return (acquire->num_aux || acquire->in.usage_type == CAM_ISP_RES_USAGE_DUAL) ?
	       -EOPNOTSUPP : 0;
}

static int camx_ife_check_source(struct csiphy_device *phy, struct v4l2_subdev *sensor,
				 const struct cam_isp_in_port_info *port,
				 struct v4l2_mbus_framefmt *frame)
{
	static const u32 codes[] = {
		[CAM_ISP_PATTERN_BAYER_RGRGRG] = MEDIA_BUS_FMT_SRGGB10_1X10,
		[CAM_ISP_PATTERN_BAYER_GRGRGR] = MEDIA_BUS_FMT_SGRBG10_1X10,
		[CAM_ISP_PATTERN_BAYER_BGBGBG] = MEDIA_BUS_FMT_SBGGR10_1X10,
		[CAM_ISP_PATTERN_BAYER_GBGBGB] = MEDIA_BUS_FMT_SGBRG10_1X10,
	};
	bool cphy = port->lane_type == CAM_ISP_LANE_TYPE_CPHY;
	const struct csiphy_lanes_cfg *lanes;
	struct media_pad *remote;

	remote = media_pad_remote_pad_first(&phy->pads[MSM_CSIPHY_PAD_SINK]);
	if (!remote || remote->entity != &sensor->entity || !phy->cfg.csi2)
		return -ENOLINK;
	lanes = &phy->cfg.csi2->lane_cfg;
	if (lanes->bus_type != (cphy ? V4L2_MBUS_CSI2_CPHY : V4L2_MBUS_CSI2_DPHY) ||
	    lanes->num_data < 1 || lanes->num_data > (cphy ? 3 : 4) ||
	    lanes->num_data != port->lane_num)
		return -EINVAL;
	if (!camx_lane_assignment_matches(lanes, port->lane_cfg) ||
	    port->test_pattern >= ARRAY_SIZE(codes))
		return -EINVAL;

	*frame = (struct v4l2_mbus_framefmt) {
		.width = camx_ife_input_width(port),
		.height = port->height,
		.code = codes[port->test_pattern],
		.field = V4L2_FIELD_NONE,
	};
	return 0;
}

static int camx_ife_validate_source(const struct camss_camx_ife *ife)
{
	struct v4l2_subdev_format format = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	const struct v4l2_mbus_framefmt *sink = &ife->phy->fmt[MSM_CSIPHY_PAD_SINK];
	const struct vfe_line *line = container_of(ife->video, struct vfe_line, video_out);
	struct media_pad *source;
	int ret;

	guard(mutex)(&ife->camss->media_dev.graph_mutex);
	source = media_pad_remote_pad_first(&ife->phy->pads[MSM_CSIPHY_PAD_SINK]);
	if (!source || source->entity != &ife->sensor->entity)
		return -ENOLINK;
	if (!camss_camx_sensor_mode_ready(ife->camx, ife->session, ife->phy->id)) {
		dev_warn_ratelimited(ife->camss->dev,
				     "camx ife phy %u sensor %s mode not ready\n",
				     ife->phy->id, ife->sensor->name);
		return -EPIPE;
	}
	if (line->id < VFE_LINE_PIX && ife->rdi[line->id].filter.dt != MIPI_CSI2_DT_RAW10)
		return 0;

	format.pad = source->index;
	ret = v4l2_subdev_call_state_active(ife->sensor, pad, get_fmt, &format);
	if (ret)
		return ret;
	if (format.format.width != sink->width || format.format.height != sink->height ||
	    format.format.code != sink->code || format.format.field != sink->field) {
		dev_warn_ratelimited(ife->camss->dev,
				     "camx ife phy %u sensor %s fmt mismatch: src %ux%u 0x%x/%u sink %ux%u 0x%x/%u\n",
				     ife->phy->id, ife->sensor->name,
				     format.format.width, format.format.height,
				     format.format.code, format.format.field,
				     sink->width, sink->height, sink->code, sink->field);
		return -EPIPE;
	}

	return 0;
}

static int camx_ife_set_formats(struct csiphy_device *phy, struct csid_device *csid,
				struct vfe_line *vfe, const struct v4l2_mbus_framefmt *frame,
				const struct cam_isp_out_port_info *out, u32 crop_width)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = MSM_CSIPHY_PAD_SINK,
		.format = *frame,
	};
	struct v4l2_format video_fmt = {};
	struct v4l2_pix_format_mplane *pix = &video_fmt.fmt.pix_mp;
	int ret;

	ret = camss_csiphy_set_format(&phy->subdev, NULL, &fmt);
	if (ret)
		return ret;
	if (fmt.format.width != frame->width || fmt.format.height != frame->height ||
	    fmt.format.code != frame->code)
		return -ERANGE;
	fmt.pad = MSM_CSID_PAD_SINK;
	fmt.format = phy->fmt[MSM_CSIPHY_PAD_SRC];
	ret = camss_csid_set_format(&csid->subdev, NULL, &fmt);
	if (ret)
		return ret;
	if (vfe->id == VFE_LINE_PIX && crop_width)
		csid->fmt[MSM_CSID_PAD_FIRST_SRC + MSM_CSID_IPP].width = crop_width;
	fmt.pad = MSM_VFE_PAD_SINK;
	fmt.format = csid->fmt[MSM_CSID_PAD_FIRST_SRC + vfe->id];
	ret = camss_vfe_set_format(&vfe->subdev, NULL, &fmt);
	if (ret)
		return ret;
	if (vfe->id != VFE_LINE_PIX) {
		ret = camss_video_get_subdev_format(&vfe->video_out, &video_fmt);
		if (ret)
			return ret;
		if (out->format == CAM_FORMAT_PLAIN128) {
			pix->width = out->width;
			pix->height = out->height;
			pix->pixelformat = V4L2_PIX_FMT_GREY;
			pix->plane_fmt[0].bytesperline = out->width;
			pix->plane_fmt[0].sizeimage = out->width * out->height;
		} else if (out->format == CAM_FORMAT_PLAIN16_10) {
			pix->width = out->width;
			pix->height = out->height;
			pix->pixelformat = V4L2_PIX_FMT_Y10;
			pix->plane_fmt[0].bytesperline = ALIGN(pix->width, 16) * 2;
			pix->plane_fmt[0].sizeimage = pix->plane_fmt[0].bytesperline * pix->height;
		} else if (pix->width != out->width || pix->height != out->height) {
			return -ERANGE;
		}
		vfe->video_out.active_fmt = video_fmt;
		return 0;
	}
	if (out->res_type != CAM_ISP_IFE_OUT_RES_RAW_DUMP) {
		enum vfe_175_ubwc_format ubwc = camss_camx_ubwc_format(out->format);
		u32 stride = ALIGN(out->width, 16);

		video_fmt.type = vfe->video_out.type;
		switch (ubwc) {
		case VFE_175_UBWC_NV12:
		case VFE_175_UBWC_NV12_4R:
			pix->pixelformat = V4L2_PIX_FMT_QC08C;
			stride = ALIGN(out->width, ubwc == VFE_175_UBWC_NV12 ? 128 : 256);
			break;
		case VFE_175_UBWC_TP10:
			pix->pixelformat = V4L2_PIX_FMT_QC10C;
			stride = ALIGN(DIV_ROUND_UP(out->width, 48) * 64, 256);
			break;
		case VFE_175_UBWC_DISABLED:
			pix->pixelformat = out->format == CAM_FORMAT_NV21 ? V4L2_PIX_FMT_NV21M :
									  V4L2_PIX_FMT_NV12M;
			break;
		}
		pix->width = out->width;
		pix->height = out->height;
		pix->field = V4L2_FIELD_NONE;
		pix->num_planes = 2;
		pix->plane_fmt[0].bytesperline = stride;
		pix->plane_fmt[1].bytesperline = stride;
		pix->plane_fmt[0].sizeimage = stride * pix->height;
		pix->plane_fmt[1].sizeimage = pix->plane_fmt[0].sizeimage / 2;
		vfe->video_out.active_fmt = video_fmt;
		return 0;
	}
	ret = camss_video_get_subdev_format(&vfe->video_out, &video_fmt);
	if (ret)
		return ret;
	if (video_fmt.fmt.pix_mp.num_planes != 1 || video_fmt.fmt.pix_mp.width != frame->width ||
	    video_fmt.fmt.pix_mp.height != frame->height ||
	    video_fmt.fmt.pix_mp.plane_fmt[0].bytesperline < frame->width * 2)
		return -EPIPE;
	vfe->video_out.active_fmt = video_fmt;

	return 0;
}

struct camx_ife_locked_vfes {
	struct vfe_device *vfe[CAMX_FULL_IFES];
	unsigned int count;
};

static struct camx_ife_locked_vfes camx_ife_lock_targets(const struct camss_camx_ife *ife,
						       const struct camss_camx_ife *peer)
{
	struct vfe_device *vfe = ife->camss->vfe;

	if (peer)
		return (struct camx_ife_locked_vfes) { .vfe = { &vfe[0], &vfe[1] }, .count = 2 };

	return (struct camx_ife_locked_vfes) { .vfe = { &vfe[ife->hw_index] }, .count = 1 };
}

/* Serialize native formats and buffers for the entire reserved route. */
DEFINE_LOCK_GUARD_1(camx_ife_videos, struct camx_ife_locked_vfes, ({
	unsigned int i, j;

	for (i = 0; i < _T->lock->count; i++) {
		struct vfe_device *vfe = _T->lock->vfe[i];

		for (j = 0; j < vfe->res->line_num; j++)
			mutex_lock_nested(&vfe->line[j].video_out.lock, i * VFE_LINE_NUM_MAX + j);
	}
	for (i = 0; i < _T->lock->count; i++) {
		struct vfe_device *vfe = _T->lock->vfe[i];

		for (j = 0; j < vfe->res->line_num; j++)
			mutex_lock_nested(&vfe->line[j].video_out.q_lock, i * VFE_LINE_NUM_MAX + j);
	}
}), ({
	int i, j;

	for (i = _T->lock->count - 1; i >= 0; i--) {
		struct vfe_device *vfe = _T->lock->vfe[i];

		for (j = vfe->res->line_num - 1; j >= 0; j--)
			mutex_unlock(&vfe->line[j].video_out.q_lock);
	}
	for (i = _T->lock->count - 1; i >= 0; i--) {
		struct vfe_device *vfe = _T->lock->vfe[i];

		for (j = vfe->res->line_num - 1; j >= 0; j--)
			mutex_unlock(&vfe->line[j].video_out.lock);
	}
}));

static void camx_ife_restore_formats(struct camss_camx_ife *ife, struct csiphy_device *phy,
				    struct vfe_device *vfe, unsigned long paths)
{
	unsigned int i;

	memcpy(phy->fmt, ife->old_phy_fmt, sizeof(ife->old_phy_fmt));
	memcpy(ife->camss->csid[ife->hw_index].fmt, ife->old_csid_fmt, sizeof(ife->old_csid_fmt));
	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX) {
		const struct camx_ife_line_format *old = &ife->old_line_fmt[i];
		struct vfe_line *line = &vfe->line[i];

		memcpy(line->fmt, old->pad, sizeof(old->pad));
		line->camx_rdi_payload = 0;
		line->camx_rdi_unpack = false;
		line->rdi_frame_inc = 0;
		line->rdi_batch_addresses = 0;
		line->camx_sync_mask = 0;
		memset(line->camx_comp_group, 0, sizeof(line->camx_comp_group));
		memset(line->camx_stripes, 0, sizeof(line->camx_stripes));
		line->camif_output = VFE_175_CAMIF_RAW;
		memset(&line->camif_ubwc, 0, sizeof(line->camif_ubwc));
		line->num_aux = 0;
		line->video_out.active_fmt = old->video;
		line->video_out.camx_reserved = false;
	}
}

static void camx_ife_restore_links(struct camss_camx_ife *ife)
{
	int i;

	for (i = ARRAY_SIZE(ife->added_links) - 1; i >= 0; i--) {
		struct media_link *link = ife->added_links[i];
		int ret;

		if (!link)
			continue;
		ret = __media_entity_setup_link(link, link->flags & ~MEDIA_LNK_FL_ENABLED);
		if (ret)
			dev_err(ife->camss->dev, "Failed to release IFE link: %d\n", ret);
		ife->added_links[i] = NULL;
	}
}

static int camx_ife_setup_link(struct camss_camx_ife *ife, unsigned int index,
			      struct media_pad *source, struct media_pad *sink)
{
	struct media_link *link = media_entity_find_link(source, sink);
	int ret;

	if (!link)
		return -ENOLINK;
	if (link->flags & MEDIA_LNK_FL_ENABLED)
		return 0;
	ret = __media_entity_setup_link(link, link->flags | MEDIA_LNK_FL_ENABLED);
	if (ret)
		return ret;
	ife->added_links[index] = link;

	return 0;
}

static void camx_ife_set_rdi_filters(const struct camss_camx_ife *ife, struct csid_device *csid)
{
	unsigned int i;
	unsigned long configured = 0;
	u8 ids[4] = {};
	bool ipp = ife->paths & BIT(VFE_LINE_PIX);

	/* The image path uses DT_ID 0 on VC 0. CSI-2 consumers share each CID. */
	if (ipp)
		ids[0] = BIT(0);
	for_each_set_bit(i, &ife->paths, VFE_LINE_PIX) {
		struct csid_rdi_filter filter = ife->rdi[i].filter;
		unsigned int j;

		if (ipp && !filter.vc && filter.dt == MIPI_CSI2_DT_RAW10)
			goto set_filter;
		for_each_set_bit(j, &configured, VFE_LINE_PIX) {
			const struct csid_rdi_filter *other = &csid->rdi_filter[j];

			if (filter.vc == other->vc && filter.dt == other->dt) {
				filter.dt_id = other->dt_id;
				goto set_filter;
			}
		}
		filter.dt_id = ffz(ids[filter.vc]);
		ids[filter.vc] |= BIT(filter.dt_id);
set_filter:
		csid->rdi_filter[i] = filter;
		configured |= BIT(i);
	}
}

/* A zero slot selects a client IRQ. Hardware composite slots are one-based here. */
static int camx_ife_assign_groups(struct vfe_line *line, const struct camx_ife_acquire *acquire)
{
	u32 ids[VFE_175_COMP_COUNT];
	unsigned int i, used = 0, first = 0;

	for (i = 0; i <= acquire->num_aux; i++) {
		const struct cam_isp_out_port_info *port = i ? &acquire->aux[i - 1] :
							       acquire->in.data;
		bool fd = port->res_type == CAM_ISP_IFE_OUT_RES_FD;
		unsigned int planes = !i || (fd && port->format != CAM_FORMAT_Y_ONLY) ? 2 : 1;
		u32 id = port->comp_grp_id;
		unsigned int group = 0;

		if (first + planes > ARRAY_SIZE(line->camx_comp_group))
			return -EINVAL;
		/* Ungrouped multi-plane outputs each need a private composite. */
		if (planes > 1 || (id && id < VFE_175_COMP_COUNT)) {
			unsigned int j;

			for (j = 0; j < used; j++)
				if (id && id == ids[j])
					break;
			if (j == ARRAY_SIZE(ids))
				return -ENOSPC;
			if (j == used)
				ids[used++] = id;
			group = j + 1;
		}
		memset(line->camx_comp_group + first, group, planes);
		first += planes;
	}

	return 0;
}

static int camx_ife_setup_hardware(struct camss_camx_ife *ife, struct csiphy_device *phy,
				   struct v4l2_subdev *sensor, const struct camx_ife_acquire *acquire,
				   const struct v4l2_mbus_framefmt *frame, unsigned long paths,
				   u32 crop_width)
{
	const struct cam_isp_in_port_info *port = &acquire->in;
	struct camss *camss = ife->camss;
	struct csid_device *csid = &camss->csid[ife->hw_index];
	struct vfe_device *vfe = &camss->vfe[ife->hw_index];
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	unsigned int i, aux_wm = 0;
	int ret;

	if (ife->is_lite) {
		if ((paths & BIT(VFE_LINE_PIX)) || acquire->num_aux)
			return -EOPNOTSUPP;
	} else if (!vfe->res->camif_wm || !csid->res->has_ipp) {
		return -ENODEV;
	}
	if ((csid->phy.en_vc & ~paths) || media_entity_is_streaming(&csid->subdev.entity))
		return -EBUSY;
	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX) {
		struct camss_video *candidate = &vfe->line[i].video_out;

		if (vb2_is_busy(&candidate->vb2_q) || media_pad_pipeline(&candidate->pad))
			return -EBUSY;
	}

	csid->camx_paths = paths;
	ret = camx_ife_setup_link(ife, 0, &phy->pads[MSM_CSIPHY_PAD_SRC],
				 &csid->pads[MSM_CSID_PAD_SINK]);
	if (ret)
		goto restore_links;
	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX) {
		ret = camx_ife_setup_link(ife, 1 + i, &csid->pads[MSM_CSID_PAD_FIRST_SRC + i],
					 &vfe->line[i].pads[MSM_VFE_PAD_SINK]);
		if (ret)
			goto restore_links;
	}

	memcpy(ife->old_phy_fmt, phy->fmt, sizeof(ife->old_phy_fmt));
	memcpy(ife->old_csid_fmt, csid->fmt, sizeof(ife->old_csid_fmt));
	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX) {
		struct camx_ife_line_format *old = &ife->old_line_fmt[i];

		memcpy(old->pad, vfe->line[i].fmt, sizeof(old->pad));
		old->video = vfe->line[i].video_out.active_fmt;
	}
	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX) {
		const struct cam_isp_out_port_info *out =
			i == VFE_LINE_PIX ? port->data : &acquire->rdi[i].out;

		ret = camx_ife_set_formats(phy, csid, &vfe->line[i], frame, out, crop_width);
		if (ret)
			goto restore_formats;
		vfe->line[i].video_out.camx_reserved = true;
		if (i < VFE_LINE_PIX)
			vfe->line[i].camx_rdi_unpack = acquire->rdi[i].filter.unpack_width;
	}
	if ((paths & BIT(VFE_LINE_PIX)) && port->usage_type != CAM_ISP_RES_USAGE_DUAL &&
	    port->data[0].res_type != CAM_ISP_IFE_OUT_RES_RAW_DUMP) {
		ret = camx_ife_assign_groups(line, acquire);
		if (ret)
			goto restore_formats;
	}
	i = paths & BIT(VFE_LINE_PIX) ? VFE_LINE_PIX : camss_camx_ife_rdi(port->data[0].res_type);
	ife->video = &vfe->line[i].video_out;
	ife->phy = phy;
	ife->sensor = sensor;
	ife->out = port->data[0];
	ife->paths = paths;
	memcpy(ife->rdi, acquire->rdi, sizeof(ife->rdi));
	camx_ife_set_rdi_filters(ife, csid);
	ife->num_aux = acquire->num_aux;
	ife->downscale_mask = 0;
	ife->stats_mask = 0;
	ife->face_detection = false;
	for (i = 0; i < ife->num_aux; i++) {
		const struct cam_isp_out_port_info *out = &acquire->aux[i];
		const struct camx_ife_stats_port *stats = camss_camx_ife_stats_port(out->res_type);
		unsigned int which = out->res_type - ife->out.res_type - 1;
		u8 wm_base = ife->out.res_type == CAM_ISP_IFE_OUT_RES_FULL ? 5 : 22;

		ife->aux[i] = *out;
		if (stats) {
			ife->stats_mask |= stats->enable;
			line->aux[aux_wm++] = (struct vfe_175_aux_output) {
				.type = stats->format == CAM_FORMAT_PLAIN64 ?
					VFE_175_AUX_STATS64 : VFE_175_AUX_STATS16,
				.wm = VFE_175_STATS_WM_BASE + out->res_type -
				      CAM_ISP_IFE_OUT_RES_STATS_HDR_BE,
			};
			continue;
		}
		if (out->res_type == CAM_ISP_IFE_OUT_RES_FD) {
			ife->face_detection = true;
			line->aux[aux_wm++] = (struct vfe_175_aux_output) {
				.type = VFE_175_AUX_FD_YUV,
				.width = out->width,
				.height = out->height,
				.wm = VFE_175_FD_LUMA_WM,
			};
			if (out->format != CAM_FORMAT_Y_ONLY)
				line->aux[aux_wm++] = (struct vfe_175_aux_output) {
					.type = out->format == CAM_FORMAT_NV21 ?
						VFE_175_AUX_FD_VU : VFE_175_AUX_FD_YUV,
					.width = out->width,
					.height = out->height / 2,
					.wm = VFE_175_FD_CHROMA_WM,
				};
			continue;
		}
		ife->downscale_mask |= BIT(which);
		line->aux[aux_wm++] = (struct vfe_175_aux_output) {
			.width = out->width,
			.height = out->height,
			.wm = wm_base + which,
		};
	}
	if (paths & BIT(VFE_LINE_PIX)) {
		line->num_aux = aux_wm;
		if (ife->out.res_type == CAM_ISP_IFE_OUT_RES_FULL)
			line->camif_output = VFE_175_CAMIF_FULL;
		else if (ife->out.res_type == CAM_ISP_IFE_OUT_RES_FULL_DISP)
			line->camif_output = VFE_175_CAMIF_DISPLAY;
	}

	return 0;

restore_formats:
	camx_ife_restore_formats(ife, phy, vfe, paths);
restore_links:
	camx_ife_restore_links(ife);
	csid->camx_paths = 0;
	return ret;
}

static void camx_ife_unpin_hardware(struct camss_camx_ife *ife)
{
	struct camss *camss = ife->camss;
	struct vfe_device *vfe = &camss->vfe[ife->hw_index];
	struct csid_device *csid = &camss->csid[ife->hw_index];
	unsigned int i;

	for_each_set_bit(i, &ife->paths, VFE_LINE_PIX)
		csid->rdi_filter[i] = (struct csid_rdi_filter) {};
	csid->ipp_split = (struct csid_ipp_split) {};
	camx_ife_restore_formats(ife, ife->phy, vfe, ife->paths);
	camx_ife_restore_links(ife);
	csid->camx_paths = 0;
	ife->paths = 0;
	ife->video = NULL;
	ife->phy = NULL;
	ife->sensor = NULL;
	ife->split_reserved = false;
}

static int camx_ife_confirm_pipeline(const struct camss_camx_ife *ife,
				      const struct media_pipeline *pipe)
{
	struct vfe_device *vfe = &ife->camss->vfe[ife->hw_index];
	unsigned int i;

	for_each_set_bit(i, &ife->paths, VFE_LINE_NUM_MAX)
		if (media_pad_pipeline(&vfe->line[i].video_out.pad) != pipe)
			return -ENOLINK;

	return 0;
}

static int camx_ife_pin_route(struct camss_camx_ife *ife, struct csiphy_device *phy,
			     struct v4l2_subdev *sensor, const struct camx_ife_acquire *acquire)
{
	const struct cam_isp_in_port_info *in = &acquire->in;
	struct camss *camss = ife->camss;
	struct camss_camx_ife *peer = NULL;
	struct camx_ife_locked_vfes locked;
	struct v4l2_mbus_framefmt frame;
	struct csid_device *master;
	u32 crop_width = 0;
	int ret;

	if (in->usage_type == CAM_ISP_RES_USAGE_DUAL) {
		if (ife->is_lite || ife->camx->num_full_ifes != CAMX_FULL_IFES ||
		    phy->base_clk_mux)
			return -EOPNOTSUPP;
		peer = &ife->camx->ifes[ife->hw_index ^ 1];
		if (peer->is_lite || peer->device || peer->split_reserved)
			return -EBUSY;
		crop_width = in->left_width;
	}

	locked = camx_ife_lock_targets(ife, peer);
	guard(camx_ife_videos)(&locked);
	guard(mutex)(&camss->media_dev.graph_mutex);
	if (media_entity_is_streaming(&phy->subdev.entity))
		return -EBUSY;
	ret = camx_ife_check_source(phy, sensor, in, &frame);
	if (ret)
		return ret;

	if (peer)
		phy->camx_csid_mask = BIT(ife->hw_index) | BIT(peer->hw_index);
	ret = camx_ife_setup_hardware(ife, phy, sensor, acquire, &frame, acquire->paths, crop_width);
	if (ret)
		goto clear_mask;
	if (peer) {
		ret = camx_ife_setup_hardware(peer, phy, sensor, acquire, &frame,
					     BIT(VFE_LINE_PIX), in->right_width);
		if (ret)
			goto unpin_primary;
	}
	phy->camx_csid_mask = 0;
	/* CamX programs the sensor mode on a separate worker. */
	phy->camx_reserving = &sensor->entity;
	ret = __media_pipeline_start(&ife->video->pad, &ife->video->pipe);
	phy->camx_reserving = NULL;
	if (ret)
		goto unpin_peer;
	ret = camx_ife_confirm_pipeline(ife, &ife->video->pipe);
	if (!ret && peer)
		ret = camx_ife_confirm_pipeline(peer, &ife->video->pipe);
	if (ret)
		goto stop_pipeline;
	if (peer) {
		master = &camss->csid[ife->hw_index];
		master->ipp_split = (struct csid_ipp_split) {
			.last_pixel = in->left_stop,
			.sync = CSID_IPP_SYNC_MASTER,
		};
		camss->csid[peer->hw_index].ipp_split = (struct csid_ipp_split) {
			.first_pixel = in->right_start,
			.last_pixel = in->right_stop,
			.master = master->id,
			.sync = CSID_IPP_SYNC_SLAVE,
		};
		ife->split = (struct camx_ife_split_input) {
			.left_end = in->left_stop,
			.right_start = in->right_start,
			.right_end = in->right_stop,
		};
		peer->split_reserved = true;
		ife->peer = peer;
	}

	return 0;

stop_pipeline:
	__media_pipeline_stop(&ife->video->pad);
unpin_peer:
	if (peer)
		camx_ife_unpin_hardware(peer);
unpin_primary:
	camx_ife_unpin_hardware(ife);
clear_mask:
	phy->camx_csid_mask = 0;
	return ret;
}

/* SM8150 CPAS uses a 32-byte bus and adds 20% CAMNOC clock headroom. */
#define CAMX_CAMNOC_WIDTH	32
#define CAMX_CAMNOC_MAX_HZ	480000000ULL
#define CAMX_CAMNOC_MIN_BPS	3000000000ULL
#define CAMX_IFE_MAX_BPS	(CAMX_CAMNOC_WIDTH * CAMX_CAMNOC_MAX_HZ)

static int camx_ife_get_buses(struct camss *camss, struct camss_camx *camx)
{
	static const char * const mnoc[] = { "hf_0_mnoc", "hf_1_mnoc" };
	static const char * const camnoc[] = { "hf_0_camnoc", "hf_1_camnoc" };
	const struct camss_resources *res = camss->res;
	struct device *dev = camss->dev;
	unsigned int i, j;

	camx->camnoc_vote = devm_clk_get(dev, "camnoc_axi");
	if (IS_ERR(camx->camnoc_vote))
		return PTR_ERR(camx->camnoc_vote);

	for (i = 0; i < ARRAY_SIZE(camx->hf); i++) {
		struct camx_ife_bus *bus = &camx->hf[i];

		for (j = 0; j < res->icc_path_num; j++) {
			if (!strcmp(res->icc_res[j].name, mnoc[i])) {
				bus->avg_floor = res->icc_res[j].icc_bw_tbl.avg;
				break;
			}
		}
		if (j == res->icc_path_num)
			return -ENODEV;
		bus->mnoc = devm_of_icc_get(dev, mnoc[i]);
		if (IS_ERR_OR_NULL(bus->mnoc))
			return PTR_ERR(bus->mnoc) ?: -ENODEV;

		if (of_property_match_string(dev->of_node, "interconnect-names", camnoc[i]) < 0)
			continue;
		bus->camnoc = devm_of_icc_get(dev, camnoc[i]);
		if (IS_ERR_OR_NULL(bus->camnoc))
			return PTR_ERR(bus->camnoc) ?: -ENODEV;
	}

	return 0;
}

static bool camx_ife_bw_valid(const struct camx_ife_bw *bw)
{
	return bw->camnoc <= CAMX_IFE_MAX_BPS * 5 / 6 && bw->memory <= CAMX_IFE_MAX_BPS;
}

static int camx_ife_set_bus(const struct camx_ife_bus *bus, const struct camx_ife_bw *bw)
{
	u64 peak = bw->camnoc ? max(bw->camnoc, CAMX_CAMNOC_MIN_BPS) : 0;
	u32 camnoc = DIV_ROUND_UP_ULL(peak, 1000);
	u32 memory = DIV_ROUND_UP_ULL(bw->memory, 1000);
	u32 avg = memory - min(memory, bus->avg_floor);
	int ret;

	/*
	 * Runtime PM already votes the floor. ICC sums average votes and
	 * takes the maximum peak. Older DTs expose only the memory path.
	 */
	ret = icc_set_bw(bus->mnoc, avg, bus->camnoc ? memory : max(memory, camnoc));
	if (ret || !bus->camnoc)
		return ret;

	return icc_set_bw(bus->camnoc, 0, camnoc);
}

static unsigned long camx_ife_camnoc_rate(const struct camx_ife_traffic *bw)
{
	u64 peak = max(bw->port[0].camnoc, bw->port[1].camnoc);

	if (!peak)
		return 0;
	peak = max(DIV_ROUND_UP_ULL(peak * 6, 5), CAMX_CAMNOC_MIN_BPS);

	return DIV_ROUND_UP_ULL(peak, CAMX_CAMNOC_WIDTH);
}

static int camx_ife_vote_bw(struct camss_camx_ife *ife, bool enable)
{
	struct camss_camx *camx = ife->camx;
	const struct camx_ife_traffic *old = &camx->applied_bw;
	struct camx_ife_traffic total = {};
	unsigned long rate;
	unsigned int i, j, k;
	int ret;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < camx->num_ifes; i++) {
		const struct camss_camx_ife *src = &camx->ifes[i];

		if (src == ife ? !enable : src->state != CAMX_IFE_STREAMING)
			continue;
		for (j = 0; j < ARRAY_SIZE(total.port); j++) {
			struct camx_ife_bw peak = {};

			/* VFE 175 delays a bandwidth reduction for three frames. */
			for (k = 0; k < ARRAY_SIZE(src->history); k++) {
				const struct camx_ife_bw *bw = &src->history[k].port[j];

				peak.camnoc = max(peak.camnoc, bw->camnoc);
				peak.memory = max(peak.memory, bw->memory);
			}
			total.port[j].camnoc += peak.camnoc;
			total.port[j].memory += peak.memory;
			if (!camx_ife_bw_valid(&total.port[j]))
				return -ERANGE;
		}
	}
	if (!memcmp(&total, old, sizeof(total)))
		return 0;

	for (i = 0; i < ARRAY_SIZE(camx->hf); i++) {
		ret = camx_ife_set_bus(&camx->hf[i], &total.port[i]);
		if (ret)
			goto restore;
	}
	rate = camx_ife_camnoc_rate(&total);
	ret = clk_set_min_rate(camx->camnoc_vote, rate);
	if (!ret && clk_get_rate(camx->camnoc_vote) < rate)
		ret = -ERANGE;
	if (ret)
		goto restore;
	camx->applied_bw = total;

	return 0;

restore:
	if (clk_set_min_rate(camx->camnoc_vote, camx_ife_camnoc_rate(old)))
		dev_err(ife->camss->dev, "Failed to restore CAMNOC rate\n");
	for (i = 0; i < ARRAY_SIZE(camx->hf); i++)
		if (camx_ife_set_bus(&camx->hf[i], &old->port[i]))
			dev_err(ife->camss->dev, "Failed to restore HF%u bandwidth\n", i);
	return ret;
}

static int camx_ife_check_path_bandwidth(const struct camss_camx_ife *ife, u64 bytes,
					u32 fps, u64 camnoc, u64 memory,
					struct camx_ife_traffic *traffic)
{
	struct camx_ife_bw *bw = &traffic->port[ife->hw_index & 1];
	u64 required;

	if (check_mul_overflow(bytes, (u64)fps, &required))
		return -ERANGE;
	bw->camnoc = max(camnoc ?: memory, required);
	bw->memory = max(memory ?: camnoc, required);

	return camx_ife_bw_valid(bw) ? 0 : -ERANGE;
}

static int camx_ife_check_bandwidth(const struct camss_camx_ife *ife,
				   const struct camx_ife_votes *votes,
				   struct camx_ife_traffic *traffic)
{
	const struct vfe_device *vfe = &ife->camss->vfe[ife->hw_index];
	u64 pixels = 0, raw = 0;
	unsigned int i;
	int ret;

	for_each_set_bit(i, &ife->paths, VFE_LINE_NUM_MAX) {
		const struct v4l2_pix_format_mplane *pix = &vfe->line[i].video_out.active_fmt.fmt.pix_mp;
		u64 *bytes = i == VFE_LINE_PIX ? &pixels : &raw;
		unsigned int j;

		for (j = 0; j < pix->num_planes; j++)
			*bytes += pix->plane_fmt[j].sizeimage;
	}
	for (i = 0; i < ife->num_aux; i++) {
		const struct cam_isp_out_port_info *out = &ife->aux[i];

		if (camss_camx_ife_stats_port(out->res_type))
			pixels += out->width;
		else if (out->res_type == CAM_ISP_IFE_OUT_RES_FD)
			pixels += (u64)ALIGN(out->width, 16) * (out->height +
						  (out->format == CAM_FORMAT_Y_ONLY ? 0 : out->height / 2));
		else
			pixels += (u64)ALIGN(out->width * 4, 16) * (out->height / 2);
	}
	if (ife->peer) {
		u64 peer_width = ife->split.right_end - ife->split.right_start + 1;
		u64 frame_width = ife->split.right_end + 1;
		u64 peer_bytes = DIV_ROUND_UP_ULL(pixels * peer_width, frame_width);

		ret = camx_ife_check_path_bandwidth(ife->peer, peer_bytes, votes->fps,
						   votes->peer_camnoc_bps,
						   votes->peer_memory_bps, traffic);
		if (ret)
			return ret;
		pixels = DIV_ROUND_UP_ULL(pixels * (ife->split.left_end + 1), frame_width);
	}

	return camx_ife_check_path_bandwidth(ife, raw + pixels, votes->fps,
					   votes->camnoc_bps, votes->memory_bps, traffic);
}

static struct clk *camx_ife_clock_vote(struct device *dev, const struct camss_clock *clocks,
				       unsigned int count, const char *name, u64 min_hz)
{
	struct clk *vote;
	unsigned int i;
	u32 max_hz = 0;
	int ret;

	if (!min_hz)
		return NULL;
	for (i = 0; i < count; i++) {
		const struct camss_clock *clock = &clocks[i];
		unsigned int j;

		if (strcmp(clock->name, name))
			continue;
		for (j = 0; j < clock->nfreqs; j++)
			max_hz = max(max_hz, clock->freq[j]);
		break;
	}
	if (i == count)
		return ERR_PTR(-ENODEV);
	if (min_hz > max_hz)
		return ERR_PTR(-ERANGE);

	vote = clk_get(dev, name);
	if (IS_ERR(vote))
		return vote;
	ret = clk_set_min_rate(vote, min_hz);
	if (!ret && clk_get_rate(vote) < min_hz)
		ret = -ERANGE;
	if (ret) {
		clk_put(vote);
		return ERR_PTR(ret);
	}

	return vote;
}

static void camx_ife_put_clock_votes(struct camss_camx_ife *ife)
{
	clk_put(ife->csid_vote);
	clk_put(ife->vfe_vote);
	ife->csid_vote = NULL;
	ife->vfe_vote = NULL;
}

static int camx_ife_take_clock_votes(struct camss_camx_ife *ife)
{
	struct camss *camss = ife->camss;
	struct vfe_device *vfe = &camss->vfe[ife->hw_index];
	struct csid_device *csid = &camss->csid[ife->hw_index];
	const char *vfe_name = camss->res->vfe_res[ife->hw_index].reg[0];
	const char *csid_name = camss->res->csid_res[ife->hw_index].clock[0];
	struct clk *vote;

	vote = camx_ife_clock_vote(camss->dev, vfe->clock, vfe->nclocks, vfe_name,
				   ife->votes.vfe_hz);
	if (IS_ERR(vote))
		return PTR_ERR(vote);
	ife->vfe_vote = vote;
	vote = camx_ife_clock_vote(camss->dev, csid->clock, csid->nclocks, csid_name,
				   ife->votes.csid_hz);
	if (IS_ERR(vote)) {
		camx_ife_put_clock_votes(ife);
		return PTR_ERR(vote);
	}
	ife->csid_vote = vote;

	return 0;
}

static int camx_ife_validate_rdi(struct camss_camx_ife *ife, struct vfe_line *line)
{
	struct v4l2_mbus_frame_desc desc = {};
	const struct camx_ife_rdi *rdi = &ife->rdi[line->id];
	const struct cam_isp_out_port_info *out = &rdi->out;
	struct media_pad *pad;
	unsigned int i;
	u32 payload = 0;
	int ret;

	pad = media_pad_remote_pad_first(&ife->phy->pads[MSM_CSIPHY_PAD_SINK]);
	if (!pad || pad->entity != &ife->sensor->entity)
		return -ENOLINK;
	ret = v4l2_subdev_call(ife->sensor, pad, get_frame_desc, pad->index, &desc);
	if (ret)
		return ret;
	if (desc.type != V4L2_MBUS_FRAME_DESC_TYPE_CSI2 ||
	    desc.num_entries > ARRAY_SIZE(desc.entry))
		return -EPIPE;
	for (i = 0; i < desc.num_entries; i++) {
		const struct v4l2_mbus_frame_desc_entry *entry = &desc.entry[i];

		if (entry->bus.csi2.vc != rdi->filter.vc || entry->bus.csi2.dt != rdi->filter.dt)
			continue;
		if (out->format == CAM_FORMAT_MIPI_RAW_10) {
			if (entry->flags & V4L2_MBUS_FRAME_DESC_FL_BLOB)
				return -EPIPE;
			payload = ALIGN(DIV_ROUND_UP(out->width * 10, 8), 16) * out->height;
		} else if (out->format == CAM_FORMAT_PLAIN16_10) {
			const struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;

			if (entry->flags & V4L2_MBUS_FRAME_DESC_FL_BLOB) {
				struct camx_sensor_pdaf pdaf;

				pdaf = camss_camx_sensor_pdaf(ife->camx, ife->session, ife->phy->id);
				if (pdaf.vc != rdi->filter.vc || pdaf.dt != rdi->filter.dt ||
				    pdaf.width != out->width || pdaf.height != out->height)
					return -EPIPE;
			}
			payload = pix->plane_fmt[0].sizeimage;
		} else if (entry->flags & V4L2_MBUS_FRAME_DESC_FL_BLOB && entry->length) {
			payload = ALIGN(entry->length, 16);
		}
		break;
	}
	if (!payload)
		return -EPIPE;
	line->camx_rdi_payload = payload;

	return 0;
}

static void camx_ife_drain(struct camss_camx_ife *ife)
{
	struct vfe_device *vfe = &ife->camss->vfe[ife->hw_index];
	unsigned int i;

	scoped_guard(spinlock_irqsave, &vfe->output_lock) {
		vfe->camx_rdi = NULL;
		ife->rdi_frame = NULL;
		WRITE_ONCE(ife->rdi_recovering, false);
	}
	for_each_set_bit(i, &ife->paths, VFE_LINE_NUM_MAX)
		vfe_flush_buffers(&vfe->line[i].video_out, VB2_BUF_STATE_ERROR);
	if (ife->peer)
		vfe_flush_buffers(ife->peer->video, VB2_BUF_STATE_ERROR);
	destroy_workqueue(ife->complete_wq);
	ife->complete_wq = NULL;
}

static int camx_ife_stop_vfes(struct vfe_device *vfe, unsigned long started)
{
	int i, ret = 0;

	for (i = VFE_LINE_NUM_MAX - 1; i >= 0; i--) {
		int err;

		if (!(started & BIT(i)))
			continue;
		err = v4l2_subdev_call(&vfe->line[i].subdev, video, s_stream, 0);
		ret = ret ?: err;
	}

	return ret;
}

static int camx_ife_stop(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;
	struct camss_video *video = ife->video;
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct csid_device *csid = &ife->camss->csid[ife->hw_index];
	struct camss_camx_ife *peer = ife->peer;
	int ret, vfe_ret, bw_ret, peer_ret = 0;

	ife->state = CAMX_IFE_RESERVED;
	camss_camx_cancel_pending(camx, ife->device);
	camx_ife_sof_irq(ife, line, false);
	ret = v4l2_subdev_call(&csid->subdev, video, s_stream, 0);
	if (peer) {
		struct csid_device *slave = &ife->camss->csid[peer->hw_index];

		peer_ret = v4l2_subdev_call(&slave->subdev, video, s_stream, 0);
	}
	vfe_ret = camx_ife_stop_vfes(to_vfe(line), ife->paths);
	if (peer) {
		struct vfe_device *vfe = &ife->camss->vfe[peer->hw_index];
		int err;

		err = camx_ife_stop_vfes(vfe, peer->paths);
		peer_ret = peer_ret ?: err;
		if (ife->flush_halt)
			vfe_175_raw_flush_halt(&vfe->line[VFE_LINE_PIX], false);
	}
	if (vfe_ret || peer_ret)
		camss_camx_csiphy_release_route(camx, video);
	camx_ife_drain(ife);
	kfifo_reset(&ife->sof);
	if (ife->flush_halt)
		vfe_175_raw_flush_halt(line, false);
	if (peer)
		camx_ife_put_clock_votes(peer);
	camx_ife_put_clock_votes(ife);
	bw_ret = camx_ife_vote_bw(ife, false);
	v4l2_pipeline_pm_put(&video->vdev.entity);
	return ret ?: vfe_ret ?: peer_ret ?: bw_ret;
}

static void camx_ife_recover_rdi(struct camss_camx_ife *ife)
{
	struct vfe_line *line = container_of(ife->video, struct vfe_line, video_out);
	struct vfe_device *vfe = to_vfe(line);
	struct csid_device *csid = &ife->camss->csid[ife->hw_index];
	struct camx_ife_frame *frame;
	unsigned int i;
	bool replay;
	int ret;

	scoped_guard(spinlock_irqsave, &vfe->output_lock) {
		frame = ife->rdi_frame;
		if (!frame || frame->rdi_state != CAMX_RDI_QUIESCE)
			return;
	}

	camx_ife_sof_irq(ife, line, false);
	ret = v4l2_subdev_call(&csid->subdev, video, s_stream, 0);
	if (ret)
		goto stop;
	ret = vfe_175_quiesce_rdi(vfe, ife->paths);
	if (ret)
		goto stop;
	camss_camx_rdi_rebase(ife);

	replay = frame->bubble && !frame->error;
	if (replay) {
		scoped_guard(spinlock_irqsave, &vfe->output_lock) {
			frame->bubble = false;
			frame->rdi_updated = 0;
			frame->rdi_done = 0;
			frame->rdi_sofs = 0;
			frame->rdi_sof.qtimer_ns = 0;
			for_each_set_bit(i, &frame->paths, VFE_LINE_PIX) {
				struct vfe_output *output = &vfe->line[i].output;

				vfe_buf_add_pending(output, output->buf[0]);
				output->buf[0] = NULL;
			}
		}
	} else {
		if (!frame->error) {
			WRITE_ONCE(frame->error, -EIO);
			camss_camx_notify_ife_error(ife, frame->link, frame->request_id);
		}
		scoped_guard(spinlock_irqsave, &vfe->output_lock) {
			ife->rdi_frame = NULL;
			WRITE_ONCE(ife->rdi_recovering, false);
		}
		for_each_set_bit(i, &ife->paths, VFE_LINE_PIX)
			vfe_flush_buffers(&vfe->line[i].video_out, VB2_BUF_STATE_ERROR);
	}
	WRITE_ONCE(ife->hfr_boundary, READ_ONCE(ife->sof_sequence) +
		   (replay && ife->hfr.period ? ife->hfr.period + 1 : 0));

	for_each_set_bit(i, &ife->paths, VFE_LINE_PIX) {
		ret = vfe_enable_output_v2(&vfe->line[i], true);
		if (ret)
			goto stop;
	}
	if (replay) {
		scoped_guard(spinlock_irqsave, &vfe->output_lock) {
			frame->rdi_state = CAMX_RDI_ARMED;
			vfe_175_reg_update_paths(vfe, frame->paths);
		}
	}
	camx_ife_sof_irq(ife, line, true);
	ret = v4l2_subdev_call(&csid->subdev, video, s_stream, 1);
	if (!ret)
		return;

stop:
	camx_ife_sof_irq(ife, line, false);
	scoped_guard(spinlock_irqsave, &vfe->output_lock)
		frame = ife->rdi_frame;
	if (frame && !frame->error) {
		WRITE_ONCE(frame->error, -EIO);
		camss_camx_notify_ife_error(ife, frame->link, frame->request_id);
	}
	camx_ife_stop(ife);
}

static int camx_ife_start(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;
	struct camss_video *video = ife->video;
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct vfe_device *vfe = to_vfe(line);
	struct csid_device *csid = &ife->camss->csid[ife->hw_index];
	struct camss_camx_ife *peer = ife->peer;
	struct vfe_line *peer_line = NULL;
	struct csid_device *peer_csid = NULL;
	bool peer_vfe_started = false, peer_csid_started = false;
	unsigned long started = 0;
	unsigned int i;
	int ret;

	ret = camx_ife_validate_source(ife);
	if (ret)
		return ret;
	for_each_set_bit(i, &ife->paths, VFE_LINE_PIX) {
		ret = camx_ife_validate_rdi(ife, &vfe->line[i]);
		if (ret)
			return ret;
	}
	if (ife->init_frame) {
		ret = camss_camx_ife_check_frame(ife, ife->init_frame);
		if (ret)
			return ret;
	}
	ret = v4l2_pipeline_pm_get(&video->vdev.entity);
	if (ret)
		return ret;
	ret = camx_ife_vote_bw(ife, true);
	if (ret)
		goto power_put;
	ret = camx_ife_take_clock_votes(ife);
	if (ret)
		goto drop_bw;
	if (peer) {
		peer->votes.vfe_hz = ife->votes.peer_vfe_hz;
		peer->votes.csid_hz = ife->votes.csid_hz;
		ret = camx_ife_take_clock_votes(peer);
		if (ret)
			goto put_votes;
		peer_line = &ife->camss->vfe[peer->hw_index].line[VFE_LINE_PIX];
		peer_csid = &ife->camss->csid[peer->hw_index];
	}

	ife->complete_wq = alloc_ordered_workqueue("camss-camx-ife", WQ_MEM_RECLAIM);
	if (!ife->complete_wq) {
		ret = -ENOMEM;
		goto put_votes;
	}
	/* A chroma CAMIF can start with no writers until CRM arms the first frame. */
	if (ife->init_frame && vfe_175_camif_has_chroma(line)) {
		ret = camss_camx_stage_ife_init(ife, ife->init_frame->request_id);
		if (ret) {
			destroy_workqueue(ife->complete_wq);
			ife->complete_wq = NULL;
			goto put_votes;
		}
	}
	if (ife->paths & BIT(VFE_LINE_PIX)) {
		line->camif_ubwc = ife->ubwc;
		camss_camx_apply_ife_iq(line, ife->init_iq);
	}
	camss_camx_free_ife_iq(ife->init_iq);
	ife->init_iq = NULL;
	if (peer_line) {
		peer_line->camif_ubwc = ife->ubwc;
		camss_camx_apply_ife_iq(peer_line, ife->peer_init_iq);
		camss_camx_free_ife_iq(ife->peer_init_iq);
		ife->peer_init_iq = NULL;
	}
	WRITE_ONCE(ife->sof_sequence, 0);
	if (ife->init_frame) {
		camx_ife_queue_frame(ife, ife->init_frame);
		ife->init_frame = NULL;
	}
	if (ife->flush_halt)
		vfe_175_raw_flush_halt(line, true);
	if (peer_line) {
		if (ife->flush_halt)
			vfe_175_raw_flush_halt(peer_line, true);
		ret = v4l2_subdev_call(&peer_line->subdev, video, s_stream, 1);
		if (ret)
			goto stop_vfes;
		peer_vfe_started = true;
	}
	for_each_set_bit(i, &ife->paths, VFE_LINE_NUM_MAX) {
		ret = v4l2_subdev_call(&vfe->line[i].subdev, video, s_stream, 1);
		if (ret)
			goto stop_vfes;
		started |= BIT(i);
	}
	if (peer_csid) {
		ret = v4l2_subdev_call(&peer_csid->subdev, video, s_stream, 1);
		if (ret)
			goto stop_vfes;
		peer_csid_started = true;
	}
	camx_ife_sof_irq(ife, line, true);
	ret = v4l2_subdev_call(&csid->subdev, video, s_stream, 1);
	if (ret) {
		camx_ife_sof_irq(ife, line, false);
		goto stop_vfes;
	}
	ife->state = CAMX_IFE_STREAMING;
	camss_camx_arm_pending(ife);

	return 0;

stop_vfes:
	if (peer_csid_started)
		v4l2_subdev_call(&peer_csid->subdev, video, s_stream, 0);
	camx_ife_stop_vfes(vfe, started);
	if (peer_vfe_started)
		v4l2_subdev_call(&peer_line->subdev, video, s_stream, 0);
	camss_camx_cancel_pending(camx, ife->device);
	camx_ife_drain(ife);
	kfifo_reset(&ife->sof);
	ife->peer_sof_request = 0;
	if (ife->flush_halt)
		vfe_175_raw_flush_halt(line, false);
	if (peer_line && ife->flush_halt)
		vfe_175_raw_flush_halt(peer_line, false);
	ife->state = CAMX_IFE_RESERVED;
put_votes:
	if (peer)
		camx_ife_put_clock_votes(peer);
	camx_ife_put_clock_votes(ife);
drop_bw:
	if (camx_ife_vote_bw(ife, false))
		dev_err(ife->camss->dev, "Failed to drop IFE bandwidth\n");
power_put:
	v4l2_pipeline_pm_put(&video->vdev.entity);
	return ret;
}

struct camss_camx_ife *camss_camx_ife_find(struct camss_camx *camx, s32 device)
{
	lockdep_assert_held(&camx->lock);
	for (unsigned int i = 0; i < camx->num_ifes; i++) {
		struct camss_camx_ife *ife = &camx->ifes[i];

		if (ife->device && ife->device == device)
			return ife;
	}

	return NULL;
}

struct camss_video *camss_camx_ife_phy_ready(struct camss_camx *camx, s32 session,
					     const struct csiphy_device *phy)
{
	lockdep_assert_held(&camx->lock);
	for (unsigned int i = 0; i < camx->num_ifes; i++) {
		struct camss_camx_ife *ife = &camx->ifes[i];

		if (ife->state == CAMX_IFE_STREAMING && ife->session == session && ife->phy == phy)
			return ife->video;
	}

	return NULL;
}

static void camx_ife_release_route(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;
	struct camss_video *video = ife->video;
	struct camss *camss = ife->camss;
	struct camx_ife_locked_vfes locked = camx_ife_lock_targets(ife, ife->peer);

	lockdep_assert_held(&camx->lock);
	if (!video)
		return;

	if (ife->state == CAMX_IFE_STREAMING)
		camx_ife_stop(ife);
	else
		camss_camx_cancel_pending(camx, ife->device);
	camss_camx_ife_discard_request(ife->init_frame);
	ife->init_frame = NULL;
	camss_camx_free_ife_iq(ife->init_iq);
	ife->init_iq = NULL;
	camss_camx_free_ife_iq(ife->peer_init_iq);
	ife->peer_init_iq = NULL;
	camss_camx_release_ife_iq_pool(ife);
	ife->state = CAMX_IFE_RESERVED;
	camss_camx_csiphy_release_route(camx, video);

	guard(camx_ife_videos)(&locked);
	guard(mutex)(&camss->media_dev.graph_mutex);
	__media_pipeline_stop(&video->pad);
	if (ife->peer) {
		camx_ife_unpin_hardware(ife->peer);
		ife->peer = NULL;
	}
	camx_ife_unpin_hardware(ife);
	memset(&ife->ubwc, 0, sizeof(ife->ubwc));
	ife->hfr = (struct camx_ife_hfr_config) {};
}

void camss_camx_ife_disconnect_sensor(struct camss_camx *camx, struct v4l2_subdev *sd)
{
	lockdep_assert_held(&camx->lock);
	for (unsigned int i = 0; i < camx->num_ifes; i++)
		if (camx->ifes[i].device && camx->ifes[i].sensor == sd)
			camx_ife_release_route(&camx->ifes[i]);
}

void camss_camx_ife_flush_work(struct camss_camx *camx)
{
	for (unsigned int i = 0; i < camx->num_ifes; i++) {
		cancel_work_sync(&camx->ifes[i].rearm);
		cancel_work_sync(&camx->ifes[i].report_sof);
	}
}

static void camx_ife_release(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;

	lockdep_assert_held(&camx->lock);
	if (!ife->device)
		return;

	camx_ife_release_route(ife);
	camss_camx_handle_drop(camx->owner, ife->device);
	ife->lease = NULL;
	ife->device = 0;
	ife->session = 0;
}

void camss_camx_ife_release(struct camss_camx *camx)
{
	for (unsigned int i = 0; i < camx->num_ifes; i++)
		camx_ife_release(&camx->ifes[i]);
}

static int camx_ife_acquire_dev(struct camss_camx *camx, struct file *file,
				void __user *arg, u32 size)
{
	struct camss_camx_ife *ife = NULL;
	struct cam_acquire_dev_cmd cmd;
	s32 handle;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.handle_type != CAM_HANDLE_USER_POINTER ||
	    cmd.num_resources != CAM_API_COMPAT_CONSTANT ||
	    cmd.resource_hdl)
		return -EINVAL;
	if (!camss_camx_handle_is_live(camx->owner, cmd.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	for (unsigned int i = 0; i < camx->num_ifes; i++) {
		if (!camx->ifes[i].device && !camx->ifes[i].split_reserved) {
			ife = &camx->ifes[i];
			break;
		}
	}
	if (!ife)
		return -EBUSY;

	handle = camss_camx_handle_alloc(camx->owner, CAMX_DEVICE_HANDLE, cmd.session_handle);
	if (handle < 0)
		return handle;
	cmd.dev_handle = handle;
	if (copy_to_user(arg, &cmd, sizeof(cmd))) {
		camss_camx_handle_drop(camx->owner, handle);
		return -EFAULT;
	}
	ife->session = cmd.session_handle;
	ife->device = handle;
	ife->lease = file;

	return 0;
}

static struct camss_camx_ife *camx_ife_owned(struct camss_camx *camx, struct file *file,
					    s32 session, s32 device)
{
	struct camss_camx_ife *ife = camss_camx_ife_find(camx, device);

	return ife && ife->lease == file && ife->session == session ? ife : NULL;
}

static int camx_ife_stage_update(struct camss_camx_ife *ife, u64 request_id,
				 struct camx_ife_frame *frame,
				 const struct camx_ife_traffic *traffic)
{
	struct camx_ife_traffic saved[ARRAY_SIZE(ife->history)];
	bool streaming = ife->state == CAMX_IFE_STREAMING;
	int ret;

	if (!traffic)
		return camss_camx_stage_ife_request(ife->camx, ife->device, request_id, frame);

	memcpy(saved, ife->history, sizeof(saved));
	memcpy(&ife->history[1], saved, sizeof(saved) - sizeof(*saved));
	ife->history[0] = *traffic;
	if (streaming) {
		ret = camx_ife_vote_bw(ife, true);
		if (ret) {
			memcpy(ife->history, saved, sizeof(saved));
			return ret;
		}
	}
	ret = camss_camx_stage_ife_request(ife->camx, ife->device, request_id, frame);
	if (ret) {
		memcpy(ife->history, saved, sizeof(saved));
		if (streaming && camx_ife_vote_bw(ife, true))
			dev_err(ife->camss->dev, "Failed to restore IFE bandwidth\n");
	}

	return ret;
}

static int camx_ife_config(struct camss_camx *camx, struct file *file,
			    void __user *arg, u32 size)
{
	struct camss_camx_ife *ife;
	struct cam_config_dev_cmd cmd;
	struct camx_ife_config config = {};
	struct camx_ife_traffic traffic = {};
	struct camx_ife_votes *votes = &config.votes;
	bool update_bw;
	struct camx_ife_frame *frame = NULL;
	struct camx_ife_iq *iq __free(camx_ife_iq) = NULL;
	struct camx_ife_iq *peer_iq __free(camx_ife_iq) = NULL;
	struct camx_ife_stripes *stripes __free(kfree) = NULL;
	int ret;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	ife = camx_ife_owned(camx, file, cmd.session_handle, cmd.dev_handle);
	if (!ife || !ife->video)
		return -ENOENT;

	ret = camss_camx_parse_ife_packet(camx->owner->mem, &cmd, ife, &config);
	if (ret)
		return ret;
	iq = config.iq;
	peer_iq = config.peer_iq;
	stripes = config.stripes;
	if (config.type == CAMX_IFE_UPDATE) {
		if (ife->state == CAMX_IFE_RESERVED)
			return -EPIPE;
		if (config.votes.vfe_hz > ife->votes.vfe_hz ||
		    config.votes.peer_vfe_hz > ife->votes.peer_vfe_hz ||
		    config.votes.csid_hz > ife->votes.csid_hz ||
		    config.hfr.period != ife->hfr.period ||
		    config.hfr.batch_outputs != ife->hfr.batch_outputs ||
		    (config.ubwc.format && memcmp(&config.ubwc, &ife->ubwc, sizeof(ife->ubwc))) ||
		    (config.flush_halt && !ife->flush_halt))
			return -EOPNOTSUPP;
	}
	update_bw = votes->camnoc_bps || votes->memory_bps ||
		    votes->peer_camnoc_bps || votes->peer_memory_bps;
	if (config.type == CAMX_IFE_UPDATE) {
		if (!update_bw && votes->fps) {
			votes->camnoc_bps = ife->votes.camnoc_bps;
			votes->memory_bps = ife->votes.memory_bps;
			votes->peer_camnoc_bps = ife->votes.peer_camnoc_bps;
			votes->peer_memory_bps = ife->votes.peer_memory_bps;
			update_bw = true;
		}
		if (!votes->fps)
			votes->fps = ife->votes.fps;
	}
	ret = camx_ife_check_bandwidth(ife, votes, &traffic);
	if (ret)
		return ret;
	if (config.num_outputs) {
		frame = camx_ife_get_frame(camx->owner->mem, ife, &config);
		if (IS_ERR(frame))
			return PTR_ERR(frame);
		frame->stripes = no_free_ptr(stripes);
	}

	if (config.type == CAMX_IFE_UPDATE) {
		frame->iq = no_free_ptr(iq);
		frame->peer_iq = no_free_ptr(peer_iq);
		ret = camx_ife_stage_update(ife, config.request_id, frame,
					    update_bw ? &traffic : NULL);
		if (ret) {
			camx_ife_sync_frame(frame, false);
			camx_ife_frame_put(frame);
		} else if (update_bw) {
			ife->votes.camnoc_bps = votes->camnoc_bps;
			ife->votes.memory_bps = votes->memory_bps;
			ife->votes.peer_camnoc_bps = votes->peer_camnoc_bps;
			ife->votes.peer_memory_bps = votes->peer_memory_bps;
			ife->votes.fps = votes->fps;
		}
		return ret;
	}
	memset(ife->history, 0, sizeof(ife->history));
	ife->history[0] = traffic;
	ife->init_frame = frame;
	if (ife->state == CAMX_IFE_CONFIGURED) {
		/* Queue the second command list after the original setup. */
		frame->iq = no_free_ptr(iq);
		frame->peer_iq = no_free_ptr(peer_iq);
		config.flush_halt |= ife->flush_halt;
	} else {
		ife->init_iq = no_free_ptr(iq);
		ife->peer_init_iq = no_free_ptr(peer_iq);
	}
	ife->ubwc = config.ubwc;
	ife->hfr = config.hfr;
	WRITE_ONCE(ife->hfr_boundary, 0);
	ife->votes = config.votes;
	ife->flush_halt = config.flush_halt;
	ife->state = CAMX_IFE_CONFIGURED;

	return 0;
}

static int camx_ife_stream(struct camss_camx *camx, struct file *file,
			   void __user *arg, u32 size, bool enable)
{
	struct camss_camx_ife *ife;
	/* Start, stop and release share the legacy handle pair. */
	struct cam_release_dev_cmd cmd;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	ife = camx_ife_owned(camx, file, cmd.session_handle, cmd.dev_handle);
	if (!ife || !ife->video)
		return -ENOENT;
	if (enable) {
		if (ife->state != CAMX_IFE_CONFIGURED)
			return -EINVAL;
		return camx_ife_start(ife);
	}
	if (ife->state != CAMX_IFE_STREAMING)
		return -EINVAL;

	return camx_ife_stop(ife);
}

static int camx_ife_acquire_hw(struct camss_camx *camx, struct file *file,
			    void __user *arg, u32 size)
{
	struct camss_camx_ife *ife;
	struct cam_acquire_hw_cmd_v1 cmd;
	struct camx_ife_acquire acquire = {};
	struct v4l2_subdev *sensor;
	unsigned int phy_id;
	int ret;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.struct_version != CAM_ACQUIRE_HW_STRUCT_VERSION_1 || cmd.reserved ||
	    cmd.handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;
	ife = camx_ife_owned(camx, file, cmd.session_handle, cmd.dev_handle);
	if (!ife)
		return -ENOENT;
	if (ife->video)
		return -EBUSY;

	ret = camx_ife_parse_port(&cmd, &acquire);
	if (ret)
		return ret;
	phy_id = acquire.in.res_type - CAM_ISP_IFE_IN_RES_PHY_0;
	if (phy_id >= ife->camss->res->csiphy_num)
		return -ENODEV;
	sensor = camss_camx_sensor_for_route(camx, cmd.session_handle, phy_id);
	if (!sensor)
		return -ENOLINK;

	return camx_ife_pin_route(ife, &ife->camss->csiphy[phy_id], sensor, &acquire);
}

static int camx_ife_release_hw(struct camss_camx *camx, struct file *file,
			    void __user *arg, u32 size)
{
	struct camss_camx_ife *ife;
	struct cam_release_hw_cmd_v1 cmd;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.struct_version != CAM_RELEASE_HW_STRUCT_VERSION_1 || cmd.reserved)
		return -EINVAL;
	ife = camx_ife_owned(camx, file, cmd.session_handle, cmd.dev_handle);
	if (!ife || !ife->video)
		return -ENOENT;

	camx_ife_release_route(ife);
	return 0;
}

static int camx_ife_release_dev(struct camss_camx *camx, struct file *file,
			    void __user *arg, u32 size)
{
	struct camss_camx_ife *ife;
	struct cam_release_dev_cmd cmd;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	ife = camx_ife_owned(camx, file, cmd.session_handle, cmd.dev_handle);
	if (!ife)
		return -ENOENT;

	camx_ife_release(ife);
	return 0;
}

static long camss_camx_ife_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct cam_control control;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return camss_camx_event_ioctl(file, cmd, arg);
	if (copy_from_user(&control, (void __user *)arg, sizeof(control)))
		return -EFAULT;
	if (control.handle_type != CAM_HANDLE_USER_POINTER || control.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (!camx->online)
		return -ENODEV;
	if (control.op_code == CAM_QUERY_CAP)
		return camx_ife_query(&camx->ife_caps, &control);
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;
	data = u64_to_user_ptr(control.handle);
	if (control.op_code == CAM_ACQUIRE_DEV)
		return camx_ife_acquire_dev(camx, file, data, control.size);
	/* The legacy ioctl writes the result payload through control.handle. */
	switch (control.op_code) {
	case CAM_CONFIG_DEV:
		return camx_ife_config(camx, file, data, control.size);
	case CAM_START_DEV:
		return camx_ife_stream(camx, file, data, control.size, true);
	case CAM_STOP_DEV:
		return camx_ife_stream(camx, file, data, control.size, false);
	case CAM_ACQUIRE_HW:
		return camx_ife_acquire_hw(camx, file, data, control.size);
	case CAM_RELEASE_HW:
		return camx_ife_release_hw(camx, file, data, control.size);
	case CAM_RELEASE_DEV:
		return camx_ife_release_dev(camx, file, data, control.size);
	default:
		return -ENOTTY;
	}
}

static int camss_camx_ife_open(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);

	guard(mutex)(&camx->lock);
	if (!camx->online)
		return -ENODEV;
	return v4l2_fh_open(file);
}

static int camss_camx_ife_close(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);

	scoped_guard(mutex, &camx->lock) {
		for (unsigned int i = 0; i < camx->num_ifes; i++)
			if (camx->ifes[i].lease == file)
				camx_ife_release(&camx->ifes[i]);
	}
	return v4l2_fh_release(file);
}

#ifdef CONFIG_COMPAT
static long camss_camx_ife_compat_ioctl(struct file *file, unsigned int cmd,
					unsigned long arg)
{
	return camss_camx_ife_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camss_camx_ife_fops = {
	.owner = THIS_MODULE,
	.open = camss_camx_ife_open,
	.release = camss_camx_ife_close,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camss_camx_ife_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camss_camx_ife_compat_ioctl,
#endif
};

int camss_camx_ife_register(struct camss *camss, struct camss_camx *camx)
{
	struct cam_isp_query_cap_cmd *caps = &camx->ife_caps;
	struct video_device *node;
	unsigned int i;
	int ret;

	ret = camx_ife_get_buses(camss, camx);
	if (ret)
		return ret;

	caps->device_iommu.non_secure = CAM_CRM_DMA_TOKEN;
	caps->device_iommu.secure = -1;
	caps->cdm_iommu.non_secure = -1;
	caps->cdm_iommu.secure = -1;
	for (i = 0; i < min(camss->res->vfe_num, camss->res->csid_num); i++) {
		struct vfe_device *vfe = &camss->vfe[i];
		struct camss_camx_ife *ife;
		bool lite = vfe_is_lite(vfe);

		if (lite) {
			if (!csid_is_lite(&camss->csid[i]))
				continue;
		} else if (!vfe->res->camif_wm || !camss->csid[i].res->has_ipp) {
			continue;
		}
		if (camx->num_ifes == ARRAY_SIZE(camx->ifes))
			return -EOVERFLOW;

		ife = &camx->ifes[camx->num_ifes];
		ife->camx = camx;
		ife->camss = camss;
		ife->hw_index = i;
		ife->is_lite = lite;
		if (!lite)
			camx->num_full_ifes++;
		INIT_WORK(&ife->rearm, camx_ife_rearm);
		INIT_WORK(&ife->report_sof, camx_ife_report_sof);
		INIT_KFIFO(ife->sof);
		atomic_set(&ife->queued_frames, 0);

		/* The legacy IFE ABI reports the v17x family on Titan 175. */
		caps->dev_caps[camx->num_ifes++] = (struct cam_isp_dev_cap_info) {
			.hw_type = lite ? CAM_ISP_HW_IFE_LITE : CAM_ISP_HW_IFE,
			.hw_version = { .major = 1, .minor = 7 },
		};
	}
	if (!camx->num_ifes)
		return -ENODEV;
	caps->num_dev = camx->num_ifes;

	node = video_device_alloc();
	if (!node)
		return -ENOMEM;
	strscpy(node->name, "cam-isp");
	node->dev_parent = camss->dev;
	node->fops = &camss_camx_ife_fops;
	node->release = video_device_release;
	video_set_drvdata(node, camx);
	ret = camss_camx_register_devnode(camx, node, CAM_IFE_DEVICE_TYPE);
	if (ret)
		return ret;
	camx->ife_node = node;
	return 0;
}
