// SPDX-License-Identifier: GPL-2.0-only

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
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

struct camx_ife_frame {
	struct camss_buffer capture;
	struct work_struct finish;
	struct camss_camx_ife *ife;
	struct cam_crm_buffer *memory[VFE_175_CAMIF_MAX_PLANES];
	struct cam_crm_dma_view dma[VFE_175_CAMIF_MAX_PLANES];
	struct vfe_175_plane_layout planes[VFE_175_CAMIF_MAX_PLANES];
	dma_addr_t addresses[VFE_175_CAMIF_MAX_PLANES];
	u32 offsets[VFE_175_CAMIF_MAX_PLANES];
	struct camx_ife_iq *iq;
	struct dma_fence *fences[CAMX_IFE_MAX_OUTPUTS];
	unsigned int num_fences;
	u64 request_id;
	enum vb2_buffer_state result;
	bool saw_sof;
};

struct camx_ife_acquire {
	struct cam_isp_in_port_info in;
	struct cam_isp_out_port_info aux[CAMX_IFE_MAX_AUX_PORTS];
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

static void camx_ife_frame_put(struct camx_ife_frame *frame)
{
	unsigned int i;

	for (i = 0; i < frame->num_fences; i++)
		dma_fence_put(frame->fences[i]);
	for_each_set_bit(i, &frame->capture.write_mask, ARRAY_SIZE(frame->memory))
		cam_crm_mem_put(frame->memory[i]);
	kvfree(frame->iq);
	kfree(frame);
}

static void camx_ife_signal_frame(struct camx_ife_frame *frame, int error)
{
	unsigned int i;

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

static void camx_ife_rearm(struct work_struct *work)
{
	struct camss_camx_ife *ife = container_of(work, struct camss_camx_ife, rearm);
	struct camss_camx *camx = ife->camx;

	guard(mutex)(&camx->lock);
	if (camx->online && ife->state == CAMX_IFE_STREAMING)
		camss_camx_arm_pending(ife);
}

static void camx_ife_finish_frame(struct work_struct *work)
{
	struct camx_ife_frame *frame = container_of(work, struct camx_ife_frame, finish);
	struct camss_camx_ife *ife = frame->ife;
	int error = frame->result == VB2_BUF_STATE_DONE ? 0 : -ECANCELED;
	unsigned int i;

	for_each_set_bit(i, &frame->capture.write_mask, ARRAY_SIZE(frame->dma)) {
		const struct cam_crm_dma_view *dma = &frame->dma[i];

		dma_sync_sgtable_for_cpu(dma->dev, dma->sgt, dma->direction);
	}
	camx_ife_signal_frame(frame, error);
	camx_ife_frame_put(frame);
	atomic_dec(&ife->queued_frames);
	if (!error)
		schedule_work(&ife->rearm);
}

static void camx_ife_done(struct camss_buffer *buf, enum vb2_buffer_state result)
{
	struct camx_ife_frame *frame = container_of(buf, struct camx_ife_frame, capture);

	frame->result = result;
	queue_work(frame->ife->complete_wq, &frame->finish);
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
	unsigned int i;

	guard(spinlock_irqsave)(&vfe->output_lock);
	ife = line->camx_ife;
	if (!ife || line->output.state != VFE_OUTPUT_ON)
		return;

	sof.sequence = ife->sof_sequence + 1;
	WRITE_ONCE(ife->sof_sequence, sof.sequence);
	sof.qtimer_ns = camss_csid_gen2_sof_ns(&ife->camss->csid[ife->hw_index], line->id);
	sof.boot_ns = ktime_get_boottime_ns();
	if (!sof.qtimer_ns)
		return;
	for (i = 0; i < ARRAY_SIZE(line->output.buf); i++) {
		struct camss_buffer *buf = line->output.buf[i];
		struct camx_ife_frame *frame;

		if (!buf || buf->done != camx_ife_done)
			continue;
		frame = container_of(buf, struct camx_ife_frame, capture);
		if (frame->saw_sof)
			continue;
		frame->saw_sof = true;
		sof.request_id = frame->request_id;
		break;
	}
	if (kfifo_put(&ife->sof, sof))
		schedule_work(&ife->report_sof);
}

static void camx_ife_sof_irq(struct camss_camx_ife *ife, struct vfe_line *line, bool enable)
{
	struct vfe_device *vfe = to_vfe(line);

	guard(spinlock_irqsave)(&vfe->output_lock);
	line->camx_ife = enable ? ife : NULL;
	if (enable)
		ife->sof_sequence = 0;
	vfe_175_sof_irq(line, enable);
}

static void camx_ife_queue_frame(struct camss_camx_ife *ife, struct camx_ife_frame *frame)
{
	struct vfe_line *line = container_of(ife->video, struct vfe_line, video_out);
	unsigned int i;

	for_each_set_bit(i, &frame->capture.write_mask, ARRAY_SIZE(frame->dma)) {
		const struct cam_crm_dma_view *dma = &frame->dma[i];

		dma_sync_sgtable_for_device(dma->dev, dma->sgt, dma->direction);
	}
	if (vfe_175_camif_has_chroma(line)) {
		struct vfe_device *vfe = to_vfe(line);

		guard(spinlock_irqsave)(&vfe->output_lock);
		memcpy(line->camif_planes, frame->planes, sizeof(line->camif_planes));
		for (i = 0; i < line->num_aux; i++)
			line->aux[i].plane = frame->planes[i + ARRAY_SIZE(line->camif_planes)];
	}
	camss_camx_apply_ife_iq(line, frame->iq);
	frame->ife = ife;
	atomic_inc(&ife->queued_frames);
	vfe_queue_buffer_v2(ife->video, &frame->capture);
}

bool camss_camx_ife_can_arm_request(const struct camss_camx_ife *ife)
{
	unsigned int limit = (ife->out.res_type == CAM_ISP_IFE_OUT_RES_RAW_DUMP ||
			      camss_camx_ife_rdi(ife->out.res_type) >= 0) ?
			     CAMSS_INIT_BUF_COUNT : 1;

	lockdep_assert_held(&ife->camx->lock);
	return ife->state == CAMX_IFE_STREAMING && atomic_read(&ife->queued_frames) < limit;
}

int camss_camx_ife_check_frame(const struct camss_camx_ife *ife,
			       const struct camx_ife_frame *frame)
{
	const struct vfe_line *line;

	lockdep_assert_held(&ife->camx->lock);
	if (!ife->video)
		return -ENOLINK;
	line = container_of(ife->video, struct vfe_line, video_out);
	return frame->planes[0].size < line->camx_rdi_payload ? -ERANGE : 0;
}

void camss_camx_ife_arm_request(struct camss_camx_ife *ife, struct camx_ife_frame *frame)
{
	lockdep_assert_held(&ife->camx->lock);
	camx_ife_queue_frame(ife, frame);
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
		int ret;

		frame->memory[index] = cam_crm_mem_get(mem, plane->handle);
		if (!frame->memory[index])
			return -ENOENT;
		__set_bit(index, &frame->capture.write_mask);
		ret = cam_crm_mem_dma_view(frame->memory[index], CAM_CRM_DMA_TOKEN,
					   DMA_FROM_DEVICE, plane->offset, plane->length, dma);
		if (ret)
			return ret;
		if (!IS_ALIGNED(dma->iova, ubwc ? SZ_4K : 16) || dma->iova > U32_MAX ||
		    plane->length - 1 > U32_MAX - dma->iova)
			return -ERANGE;
		for_each_set_bit(j, &frame->capture.write_mask, index) {
			u32 offset = frame->offsets[j];

			if (frame->dma[j].dmabuf == dma->dmabuf &&
			    (u64)offset + frame->planes[j].size > plane->offset &&
			    (u64)plane->offset + plane->length > offset)
				return -EINVAL;
		}
		frame->offsets[index] = plane->offset;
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
	struct camx_ife_frame *frame;
	unsigned int i, first = 0;
	int ret;

	frame = kzalloc_obj(*frame, GFP_KERNEL_ACCOUNT);
	if (!frame)
		return ERR_PTR(-ENOMEM);
	for (i = 0; i <= ife->num_aux; i++) {
		if (i) {
			const struct cam_isp_out_port_info *port = &ife->aux[i - 1];

			num_planes = port->res_type == CAM_ISP_IFE_OUT_RES_FD &&
				     port->format != CAM_FORMAT_Y_ONLY ? 2 : 1;
		}
		if (config->outputs[i].num_planes) {
			ret = camx_ife_map_output(mem, &config->outputs[i], first, ubwc && !i, frame);
			if (ret) {
				camx_ife_frame_put(frame);
				return ERR_PTR(ret);
			}
		}
		first += num_planes;
	}

	frame->capture.extended_addr = frame->addresses;
	frame->capture.stats_mask = config->stats_mask;
	frame->capture.done = camx_ife_done;
	frame->request_id = config->request_id;
	INIT_WORK(&frame->finish, camx_ife_finish_frame);

	return frame;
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

static int camx_ife_parse_port(const struct cam_acquire_hw_cmd_v1 *cmd,
			       struct camx_ife_acquire *acquire)
{
	const size_t prefix = offsetof(struct cam_isp_acquire_hw_info, data);
	struct cam_isp_acquire_hw_info info;
	struct cam_isp_in_port_info *port = &acquire->in;
	const struct cam_isp_out_port_info *out = &port->data[0];
	unsigned int i;
	u64 address;
	size_t available, aux_size;

	if (cmd->data_size < sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, u64_to_user_ptr(cmd->resource_hdl), prefix))
		return -EFAULT;
	available = cmd->data_size - prefix;
	if (info.input_info_size > available ||
	    info.input_info_offset > available - info.input_info_size)
		return -EINVAL;
	if (info.common_info_version != CAM_ISP_ACQUIRE_COMMON_VER0 ||
	    info.common_info_size || info.common_info_offset || info.num_inputs != 1 ||
	    info.input_info_version != CAM_ISP_ACQUIRE_INPUT_VER0)
		return -EOPNOTSUPP;
	if (info.input_info_size < sizeof(*port) ||
	    check_add_overflow(cmd->resource_hdl, prefix + info.input_info_offset, &address))
		return -EINVAL;
	if (copy_from_user(port, u64_to_user_ptr(address), sizeof(*port)))
		return -EFAULT;

	if (!port->num_out_res || port->num_out_res > CAMX_IFE_MAX_OUTPUTS ||
	    port->res_type < CAM_ISP_IFE_IN_RES_PHY_0 ||
	    port->res_type > CAM_ISP_IFE_IN_RES_PHY_3 ||
	    port->lane_type > CAM_ISP_LANE_TYPE_CPHY || port->vc > 3 || port->dt > 0x3f ||
	    port->usage_type != CAM_ISP_RES_USAGE_SINGLE || port->batch_size > 1 || port->dsp_mode)
		return -EOPNOTSUPP;
	aux_size = (port->num_out_res - 1) * sizeof(*out);
	if (port->reserved || info.input_info_size != sizeof(*port) + aux_size ||
	    port->left_start || port->line_start || !port->left_width || !port->height ||
	    port->left_stop != port->left_width - 1 || port->line_stop != port->height - 1)
		return -EINVAL;
	if (aux_size) {
		if (check_add_overflow(address, sizeof(*port), &address))
			return -EINVAL;
		if (copy_from_user(acquire->aux, u64_to_user_ptr(address), aux_size))
			return -EFAULT;
		for (i = 0; i < port->num_out_res - 1; i++) {
			u32 id = acquire->aux[i].res_type;

			if (id == CAM_ISP_IFE_OUT_RES_FULL || id == CAM_ISP_IFE_OUT_RES_FULL_DISP) {
				if (out->res_type == CAM_ISP_IFE_OUT_RES_FULL ||
				    out->res_type == CAM_ISP_IFE_OUT_RES_FULL_DISP)
					return -EOPNOTSUPP;
				swap(port->data[0], acquire->aux[i]);
			}
		}
	}
	if (out->reserved || out->split_point || out->secure_mode)
		return -EOPNOTSUPP;
	if (camss_camx_ife_rdi(out->res_type) < 0 &&
	    (port->vc || port->dt != MIPI_CSI2_DT_RAW10 || port->format != CAM_FORMAT_MIPI_RAW_10))
		return -EOPNOTSUPP;
	switch (out->res_type) {
	case CAM_ISP_IFE_OUT_RES_RDI_0 ... CAM_ISP_IFE_OUT_RES_RDI_2:
		if (aux_size || port->dt < 0x10 || !out->width || !out->height ||
		    (u64)out->width * out->height > U32_MAX)
			return -EOPNOTSUPP;
		if (out->format == CAM_FORMAT_MIPI_RAW_10) {
			if (port->vc || port->dt != MIPI_CSI2_DT_RAW10 ||
			    port->format != CAM_FORMAT_MIPI_RAW_10 ||
			    out->width != port->left_width || out->height != port->height)
				return -EOPNOTSUPP;
		} else if (out->format != CAM_FORMAT_PLAIN128) {
			return -EOPNOTSUPP;
		}
		break;
	case CAM_ISP_IFE_OUT_RES_RAW_DUMP:
		if (aux_size || out->format != CAM_FORMAT_PLAIN16_10 ||
		    out->width != port->left_width ||
		    out->height != port->height)
			return -EOPNOTSUPP;
		break;
	case CAM_ISP_IFE_OUT_RES_FULL:
	case CAM_ISP_IFE_OUT_RES_FULL_DISP:
		if ((out->format != CAM_FORMAT_NV12 && out->format != CAM_FORMAT_NV21 &&
		     !camss_camx_ubwc_format(out->format)) ||
		    !out->width || !out->height || (out->width | out->height) & 1 ||
		    out->width > min(port->left_width, 4096U) ||
		    out->height > min(port->height, 4096U))
			return -EOPNOTSUPP;
		break;
	default:
		return -EOPNOTSUPP;
	}
	for (i = 0; i < port->num_out_res - 1; i++) {
		const struct cam_isp_out_port_info *aux = &acquire->aux[i];
		const struct camx_ife_stats_port *stats = camss_camx_ife_stats_port(aux->res_type);
		unsigned int j;

		if (aux->reserved || aux->split_point || aux->secure_mode)
			return -EOPNOTSUPP;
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
			    aux->width > min(port->left_width, 1920U) ||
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
	u32 lane_cfg = 0;
	unsigned int i;

	remote = media_pad_remote_pad_first(&phy->pads[MSM_CSIPHY_PAD_SINK]);
	if (!remote || remote->entity != &sensor->entity || !phy->cfg.csi2)
		return -ENOLINK;
	lanes = &phy->cfg.csi2->lane_cfg;
	if (lanes->bus_type != (cphy ? V4L2_MBUS_CSI2_CPHY : V4L2_MBUS_CSI2_DPHY) ||
	    lanes->num_data < 1 || lanes->num_data > (cphy ? 3 : 4) ||
	    lanes->num_data != port->lane_num)
		return -EINVAL;
	for (i = 0; i < lanes->num_data; i++)
		lane_cfg |= (u32)lanes->data[i].pos << (4 * i);
	if (lane_cfg != port->lane_cfg || port->test_pattern >= ARRAY_SIZE(codes))
		return -EINVAL;

	*frame = (struct v4l2_mbus_framefmt) {
		.width = port->left_width,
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
	struct media_pad *source;
	int ret;

	guard(mutex)(&ife->camss->media_dev.graph_mutex);
	source = media_pad_remote_pad_first(&ife->phy->pads[MSM_CSIPHY_PAD_SINK]);
	if (!source || source->entity != &ife->sensor->entity)
		return -ENOLINK;
	if (!camss_camx_sensor_mode_ready(ife->camx, ife->session, ife->phy->id))
		return -EPIPE;
	if (ife->out.format == CAM_FORMAT_PLAIN128 && camss_camx_ife_rdi(ife->out.res_type) >= 0)
		return 0;

	format.pad = source->index;
	ret = v4l2_subdev_call_state_active(ife->sensor, pad, get_fmt, &format);
	if (ret)
		return ret;
	if (format.format.width != sink->width || format.format.height != sink->height ||
	    format.format.code != sink->code || format.format.field != sink->field)
		return -EPIPE;

	return 0;
}

static int camx_ife_set_formats(struct csiphy_device *phy, struct csid_device *csid,
				struct vfe_line *vfe, const struct v4l2_mbus_framefmt *frame,
				const struct cam_isp_out_port_info *out)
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

static void camx_ife_restore_formats(struct camss_camx_ife *ife, struct csiphy_device *phy,
				    struct vfe_line *line)
{
	memcpy(phy->fmt, ife->old_phy_fmt, sizeof(ife->old_phy_fmt));
	memcpy(ife->camss->csid[ife->hw_index].fmt, ife->old_csid_fmt, sizeof(ife->old_csid_fmt));
	memcpy(line->fmt, ife->old_vfe_fmt, sizeof(ife->old_vfe_fmt));
	line->camx_rdi_payload = 0;
	line->camif_output = VFE_175_CAMIF_RAW;
	memset(&line->camif_ubwc, 0, sizeof(line->camif_ubwc));
	line->num_aux = 0;
	line->video_out.active_fmt = ife->old_video_fmt;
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

static int camx_ife_pin_route(struct camss_camx_ife *ife, struct csiphy_device *phy,
			      struct v4l2_subdev *sensor,
			      const struct camx_ife_acquire *acquire)
{
	const struct cam_isp_in_port_info *port = &acquire->in;
	struct camss *camss = ife->camss;
	struct csid_device *csid = &camss->csid[ife->hw_index];
	int rdi = camss_camx_ife_rdi(port->data[0].res_type);
	struct vfe_line *line = &camss->vfe[ife->hw_index].line[rdi < 0 ? VFE_LINE_PIX : rdi];
	struct camss_video *video = &line->video_out;
	struct v4l2_mbus_framefmt frame;
	struct media_link *links[2];
	unsigned int i, aux_wm = 0;
	int ret;

	guard(mutex)(&video->lock);
	guard(mutex)(&video->q_lock);
	guard(mutex)(&camss->media_dev.graph_mutex);
	if (vb2_is_busy(&video->vb2_q) || media_pad_pipeline(&video->pad) ||
	    media_entity_is_streaming(&phy->subdev.entity) ||
	    media_entity_is_streaming(&csid->subdev.entity))
		return -EBUSY;
	if (!to_vfe(line)->res->camif_wm || !csid->res->has_ipp)
		return -ENODEV;
	if (csid->phy.en_vc & ~BIT(line->id))
		return -EBUSY;
	ret = camx_ife_check_source(phy, sensor, port, &frame);
	if (ret)
		return ret;

	links[0] = media_entity_find_link(&phy->pads[MSM_CSIPHY_PAD_SRC],
					  &csid->pads[MSM_CSID_PAD_SINK]);
	links[1] = media_entity_find_link(&csid->pads[MSM_CSID_PAD_FIRST_SRC + line->id],
					  &line->pads[MSM_VFE_PAD_SINK]);
	if (!links[0] || !links[1])
		return -ENOLINK;
	for (i = 0; i < ARRAY_SIZE(links); i++) {
		struct media_link *link = links[i];

		if (link->flags & MEDIA_LNK_FL_ENABLED)
			continue;
		ret = __media_entity_setup_link(link, link->flags | MEDIA_LNK_FL_ENABLED);
		if (ret)
			goto restore_links;
		ife->added_links[i] = link;
	}

	memcpy(ife->old_phy_fmt, phy->fmt, sizeof(ife->old_phy_fmt));
	memcpy(ife->old_csid_fmt, csid->fmt, sizeof(ife->old_csid_fmt));
	memcpy(ife->old_vfe_fmt, line->fmt, sizeof(ife->old_vfe_fmt));
	ife->old_video_fmt = video->active_fmt;
	ret = camx_ife_set_formats(phy, csid, line, &frame, &port->data[0]);
	if (ret)
		goto restore_formats;
	/* CamX programs the sensor mode on a separate worker. */
	phy->camx_reserving = &sensor->entity;
	ret = __media_pipeline_start(&video->pad, &video->pipe);
	phy->camx_reserving = NULL;
	if (ret)
		goto restore_formats;
	ife->video = video;
	ife->phy = phy;
	ife->sensor = sensor;
	ife->out = port->data[0];
	if (rdi >= 0)
		csid->rdi_filter[rdi] = (struct csid_rdi_filter) { .vc = port->vc, .dt = port->dt };
	ife->num_aux = port->num_out_res - 1;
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
	line->num_aux = aux_wm;
	if (ife->out.res_type == CAM_ISP_IFE_OUT_RES_FULL)
		line->camif_output = VFE_175_CAMIF_FULL;
	else if (ife->out.res_type == CAM_ISP_IFE_OUT_RES_FULL_DISP)
		line->camif_output = VFE_175_CAMIF_DISPLAY;

	return 0;

restore_formats:
	camx_ife_restore_formats(ife, phy, line);
restore_links:
	camx_ife_restore_links(ife);
	return ret;
}

static int camx_ife_check_bandwidth(const struct camss_camx_ife *ife,
				    const struct camx_ife_votes *votes)
{
	const struct camss_resources *res = ife->camss->res;
	const struct v4l2_pix_format_mplane *pix = &ife->video->active_fmt.fmt.pix_mp;
	const char *name = ife->hw_index ? "hf_1_mnoc" : "hf_0_mnoc";
	u64 size = pix->plane_fmt[0].sizeimage;
	u64 required;
	unsigned int i;

	if (pix->num_planes == 2)
		size += pix->plane_fmt[1].sizeimage;
	for (i = 0; i < ife->num_aux; i++) {
		const struct cam_isp_out_port_info *out = &ife->aux[i];

		if (camss_camx_ife_stats_port(out->res_type))
			size += out->width;
		else if (out->res_type == CAM_ISP_IFE_OUT_RES_FD)
			size += (u64)ALIGN(out->width, 16) * (out->height +
						 (out->format == CAM_FORMAT_Y_ONLY ? 0 : out->height / 2));
		else
			size += (u64)ALIGN(out->width * 4, 16) * (out->height / 2);
	}
	required = max3(votes->camnoc_bps, votes->memory_bps, size * votes->fps);
	if (!required)
		return 0;
	for (i = 0; i < res->icc_path_num; i++) {
		const struct resources_icc *path = &res->icc_res[i];

		if (!strcmp(path->name, name))
			return required <= (u64)path->icc_bw_tbl.avg * 1000 ? 0 : -ERANGE;
	}

	return -ENODEV;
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
	const char *vfe_name = ife->hw_index ? "vfe1" : "vfe0";
	const char *csid_name = ife->hw_index ? "vfe1_csid" : "vfe0_csid";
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

static int camx_ife_validate_rdi(struct camss_camx_ife *ife, const struct csid_device *csid,
				struct vfe_line *line)
{
	struct v4l2_mbus_frame_desc desc = {};
	const struct csid_rdi_filter *filter;
	struct media_pad *pad;
	unsigned int i;
	u32 payload = 0;
	int ret;

	if (line->id == VFE_LINE_PIX)
		return 0;
	filter = &csid->rdi_filter[line->id];
	pad = media_pad_remote_pad_first(&ife->phy->pads[MSM_CSIPHY_PAD_SINK]);
	if (!pad || pad->entity != &ife->sensor->entity)
		return -ENOLINK;
	ret = v4l2_subdev_call(ife->sensor, pad, get_frame_desc, pad->index, &desc);
	if (ret)
		return ret;
	if (desc.type != V4L2_MBUS_FRAME_DESC_TYPE_CSI2)
		return -EPIPE;
	for (i = 0; i < desc.num_entries; i++) {
		const struct v4l2_mbus_frame_desc_entry *entry = &desc.entry[i];

		if (entry->bus.csi2.vc != filter->vc || entry->bus.csi2.dt != filter->dt)
			continue;
		if (ife->out.format == CAM_FORMAT_MIPI_RAW_10) {
			if (entry->flags & V4L2_MBUS_FRAME_DESC_FL_BLOB)
				return -EPIPE;
			payload = ALIGN(DIV_ROUND_UP(ife->out.width * 10, 8), 16) * ife->out.height;
		} else if (entry->flags & V4L2_MBUS_FRAME_DESC_FL_BLOB && entry->length) {
			payload = ALIGN(entry->length, 16);
		}
		break;
	}
	if (!payload)
		return -EPIPE;
	if (ife->init_frame && ife->init_frame->planes[0].size < payload)
		return -ERANGE;
	line->camx_rdi_payload = payload;

	return 0;
}

static void camx_ife_drain(struct camss_camx_ife *ife)
{
	vfe_flush_buffers(ife->video, VB2_BUF_STATE_ERROR);
	destroy_workqueue(ife->complete_wq);
	ife->complete_wq = NULL;
}

static int camx_ife_stop(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;
	struct camss_video *video = ife->video;
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct csid_device *csid = &ife->camss->csid[ife->hw_index];
	int ret, vfe_ret;

	ife->state = CAMX_IFE_RESERVED;
	camss_camx_cancel_pending(camx, ife->device);
	camx_ife_sof_irq(ife, line, false);
	ret = v4l2_subdev_call(&csid->subdev, video, s_stream, 0);
	vfe_ret = v4l2_subdev_call(&line->subdev, video, s_stream, 0);
	camx_ife_drain(ife);
	kfifo_reset(&ife->sof);
	if (ife->flush_halt)
		vfe_175_raw_flush_halt(line, false);
	camx_ife_put_clock_votes(ife);
	v4l2_pipeline_pm_put(&video->vdev.entity);
	return ret ?: vfe_ret;
}

static int camx_ife_start(struct camss_camx_ife *ife)
{
	struct camss_camx *camx = ife->camx;
	struct camss_video *video = ife->video;
	struct camx_ife_frame *init_frame = ife->init_frame;
	struct vfe_line *line = container_of(video, struct vfe_line, video_out);
	struct csid_device *csid = &ife->camss->csid[ife->hw_index];
	int ret;

	ret = camx_ife_validate_source(ife);
	if (ret)
		return ret;
	ret = camx_ife_validate_rdi(ife, csid, line);
	if (ret)
		return ret;
	ret = v4l2_pipeline_pm_get(&video->vdev.entity);
	if (ret)
		return ret;
	ret = camx_ife_take_clock_votes(ife);
	if (ret)
		goto power_put;

	ife->complete_wq = alloc_ordered_workqueue("camss-camx-ife", WQ_MEM_RECLAIM);
	if (!ife->complete_wq) {
		ret = -ENOMEM;
		goto put_votes;
	}
	line->camif_ubwc = ife->ubwc;
	camss_camx_apply_ife_iq(line, ife->init_iq);
	kvfree(ife->init_iq);
	ife->init_iq = NULL;
	if (init_frame) {
		ife->init_frame = NULL;
		camx_ife_queue_frame(ife, init_frame);
	}
	if (ife->flush_halt)
		vfe_175_raw_flush_halt(line, true);
	ret = v4l2_subdev_call(&line->subdev, video, s_stream, 1);
	if (ret)
		goto flush;
	ret = v4l2_subdev_call(&csid->subdev, video, s_stream, 1);
	if (ret) {
		v4l2_subdev_call(&line->subdev, video, s_stream, 0);
		goto flush;
	}
	ife->state = CAMX_IFE_STREAMING;
	camx_ife_sof_irq(ife, line, true);
	camss_camx_arm_pending(ife);

	return 0;

flush:
	camss_camx_cancel_pending(camx, ife->device);
	camx_ife_drain(ife);
	if (ife->flush_halt)
		vfe_175_raw_flush_halt(line, false);
	ife->state = CAMX_IFE_RESERVED;
put_votes:
	camx_ife_put_clock_votes(ife);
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
	struct vfe_line *line;

	lockdep_assert_held(&camx->lock);
	if (!video)
		return;

	if (ife->state == CAMX_IFE_STREAMING)
		camx_ife_stop(ife);
	else
		camss_camx_cancel_pending(camx, ife->device);
	camss_camx_ife_discard_request(ife->init_frame);
	ife->init_frame = NULL;
	kvfree(ife->init_iq);
	ife->init_iq = NULL;
	ife->state = CAMX_IFE_RESERVED;
	camss_camx_csiphy_release_route(camx, video);

	line = container_of(video, struct vfe_line, video_out);
	guard(mutex)(&video->lock);
	guard(mutex)(&video->q_lock);
	guard(mutex)(&ife->camss->media_dev.graph_mutex);
	__media_pipeline_stop(&video->pad);
	if (line->id < VFE_LINE_PIX)
		ife->camss->csid[0].rdi_filter[line->id] = (struct csid_rdi_filter) {};
	camx_ife_restore_formats(ife, ife->phy, line);
	camx_ife_restore_links(ife);
	ife->video = NULL;
	ife->phy = NULL;
	ife->sensor = NULL;
	memset(&ife->ubwc, 0, sizeof(ife->ubwc));
}

void camss_camx_ife_disconnect_sensor(struct camss_camx *camx, struct v4l2_subdev *sd)
{
	lockdep_assert_held(&camx->lock);
	for (unsigned int i = 0; i < camx->num_ifes; i++)
		if (camx->ifes[i].sensor == sd)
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
		if (!camx->ifes[i].device) {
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

static int camx_ife_config(struct camss_camx *camx, struct file *file,
			    void __user *arg, u32 size)
{
	struct camss_camx_ife *ife;
	struct cam_config_dev_cmd cmd;
	struct camx_ife_config config = {};
	struct camx_ife_frame *frame = NULL;
	struct camx_ife_iq *iq __free(kvfree) = NULL;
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
	if (config.type == CAMX_IFE_INIT && ife->state != CAMX_IFE_RESERVED)
		return -EBUSY;
	if (config.type == CAMX_IFE_UPDATE) {
		if (ife->state == CAMX_IFE_RESERVED)
			return -EPIPE;
		if (config.votes.vfe_hz > ife->votes.vfe_hz ||
		    config.votes.csid_hz > ife->votes.csid_hz ||
		    (config.ubwc.format && memcmp(&config.ubwc, &ife->ubwc, sizeof(ife->ubwc))) ||
		    (config.flush_halt && !ife->flush_halt))
			return -EOPNOTSUPP;
	}
	ret = camx_ife_check_bandwidth(ife, &config.votes);
	if (ret)
		return ret;
	if (config.num_outputs) {
		frame = camx_ife_get_frame(camx->owner->mem, ife, &config);
		if (IS_ERR(frame))
			return PTR_ERR(frame);
	}

	if (config.type == CAMX_IFE_UPDATE) {
		frame->iq = no_free_ptr(iq);
		ret = camss_camx_stage_ife_request(camx, ife->device, config.request_id, frame);
		if (ret)
			camx_ife_frame_put(frame);
		return ret;
	}
	ife->init_frame = frame;
	ife->init_iq = no_free_ptr(iq);
	ife->ubwc = config.ubwc;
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
	struct camx_ife_acquire acquire;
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
		return -ENOTTY;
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

	caps->device_iommu.non_secure = CAM_CRM_DMA_TOKEN;
	caps->device_iommu.secure = -1;
	caps->cdm_iommu.non_secure = -1;
	caps->cdm_iommu.secure = -1;
	for (i = 0; i < min(camss->res->vfe_num, camss->res->csid_num); i++) {
		struct vfe_device *vfe = &camss->vfe[i];
		struct camss_camx_ife *ife;

		if (!vfe->res->camif_wm || vfe_is_lite(vfe) || !camss->csid[i].res->has_ipp)
			continue;
		if (camx->num_ifes == ARRAY_SIZE(camx->ifes))
			return -EOVERFLOW;

		ife = &camx->ifes[camx->num_ifes];
		ife->camx = camx;
		ife->camss = camss;
		ife->hw_index = i;
		INIT_WORK(&ife->rearm, camx_ife_rearm);
		INIT_WORK(&ife->report_sof, camx_ife_report_sof);
		INIT_KFIFO(ife->sof);
		atomic_set(&ife->queued_frames, 0);

		/* The legacy IFE ABI reports the v17x family on Titan 175. */
		caps->dev_caps[camx->num_ifes++] = (struct cam_isp_dev_cap_info) {
			.hw_type = CAM_ISP_HW_IFE,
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
