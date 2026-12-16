// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-170.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */

#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>

#include "camss.h"
#include "camss-camx.h"
#include "camss-vfe.h"
#include "camss-vfe-17x.h"

#define VFE_GLOBAL_RESET_CMD			(0x018)
#define		GLOBAL_RESET_CMD_CORE		BIT(0)
#define		GLOBAL_RESET_CMD_CAMIF		BIT(1)
#define		GLOBAL_RESET_CMD_BUS		BIT(2)
#define		GLOBAL_RESET_CMD_BUS_BDG	BIT(3)
#define		GLOBAL_RESET_CMD_REGISTER	BIT(4)
#define		GLOBAL_RESET_CMD_PM		BIT(5)
#define		GLOBAL_RESET_CMD_BUS_MISR	BIT(6)
#define		GLOBAL_RESET_CMD_TESTGEN	BIT(7)
#define		GLOBAL_RESET_CMD_DSP		BIT(8)
#define		GLOBAL_RESET_CMD_IDLE_CGC	BIT(9)
#define		GLOBAL_RESET_CMD_RDI0		BIT(10)
#define		GLOBAL_RESET_CMD_RDI1		BIT(11)
#define		GLOBAL_RESET_CMD_RDI2		BIT(12)
#define		GLOBAL_RESET_CMD_RDI3		BIT(13)
#define		GLOBAL_RESET_CMD_VFE_DOMAIN	BIT(30)
#define		GLOBAL_RESET_CMD_RESET_BYPASS	BIT(31)

#define VFE_CORE_CFG				(0x050)
#define		CFG_PIXEL_PATTERN_RGGB		(0x0)
#define		CFG_PIXEL_PATTERN_GRBG		(0x1)
#define		CFG_PIXEL_PATTERN_BGGR		(0x2)
#define		CFG_PIXEL_PATTERN_GBRG		(0x3)
#define		CFG_PIXEL_PATTERN_YCBYCR	(0x4)
#define		CFG_PIXEL_PATTERN_YCRYCB	(0x5)
#define		CFG_PIXEL_PATTERN_CBYCRY	(0x6)
#define		CFG_PIXEL_PATTERN_CRYCBY	(0x7)
#define		CFG_EXTERNAL_REG_UPDATE_EN	BIT(4)

#define VFE_IRQ_CMD				(0x058)
#define		CMD_GLOBAL_CLEAR		BIT(0)

#define VFE_IRQ_MASK_0					(0x05c)
#define		MASK_0_CAMIF_SOF			BIT(0)
#define		MASK_0_CAMIF_EOF			BIT(1)
#define		MASK_0_CAMIF_REG_UPDATE			BIT(4)
#define		MASK_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		MASK_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 8)
#define		MASK_0_BUS_IRQ				BIT(9)
#define		MASK_0_IMAGE_COMPOSITE_DONE_n(n)	BIT((n) + 25)
#define		MASK_0_RESET_ACK			BIT(31)

#define VFE_IRQ_MASK_1					(0x060)
#define		MASK_1_CAMIF_ERROR			BIT(0)
#define		MASK_1_VIOLATION			BIT(7)
#define		MASK_1_BUS_BDG_HALT_ACK			BIT(8)
#define		MASK_1_IMAGE_MASTER_n_BUS_OVERFLOW(n)	BIT((n) + 9)
#define		MASK_1_RDI_SOF(n)			BIT((n) + 27)

#define VFE_IRQ_CLEAR_0					(0x064)
#define VFE_IRQ_CLEAR_1					(0x068)

#define VFE_IRQ_STATUS_0				(0x06c)
#define		STATUS_0_CAMIF_SOF			BIT(0)
#define		STATUS_0_CAMIF_REG_UPDATE		BIT(4)
#define		STATUS_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		STATUS_0_RDI_REG_UPDATES			GENMASK(7, 5)
#define		STATUS_0_IMAGE_MASTER_PING_PONG(n)	BIT((n) + 8)
#define		STATUS_0_IMAGE_COMPOSITE_DONE(n)	BIT((n) + 25)
#define		STATUS_0_RESET_ACK			BIT(31)

#define VFE_IRQ_STATUS_1				(0x070)
#define		STATUS_1_VIOLATION			BIT(7)
#define		STATUS_1_BUS_BDG_HALT_ACK		BIT(8)
#define		STATUS_1_RDI_SOF(n)			BIT((n) + 27)
#define		STATUS_1_RDI_SOFS			GENMASK(29, 27)

#define VFE_VIOLATION_STATUS			(0x07c)

#define		CFG_VSYNC_SYNC_EDGE		(0)
#define			VSYNC_ACTIVE_HIGH	(0)
#define			VSYNC_ACTIVE_LOW	(1)
#define		CFG_HSYNC_SYNC_EDGE		(1)
#define			HSYNC_ACTIVE_HIGH	(0)
#define			HSYNC_ACTIVE_LOW	(1)
#define		CFG_VFE_SUBSAMPLE_ENABLE	BIT(4)
#define		CFG_BUS_SUBSAMPLE_ENABLE	BIT(5)
#define		CFG_BINNING_EN			BIT(9)
#define		CFG_FRAME_BASED_EN		BIT(10)
#define VFE_CAMIF_EPOCH_IRQ			(0x4a0)

#define VFE_REG_UPDATE_CMD			(0x4ac)
#define		REG_UPDATE_CAMIF		BIT(0)
#define		REG_UPDATE_RDI(n)		BIT(1 + (n))

#define VFE_BUS_IRQ_MASK(n)		(0x2044 + (n) * 4)
#define VFE_BUS_IRQ_CLEAR(n)		(0x2050 + (n) * 4)
#define VFE_BUS_IRQ_STATUS(n)		(0x205c + (n) * 4)
#define		STATUS0_COMP_RESET_DONE		BIT(0)
#define		STATUS0_COMP_REG_UPDATE0_DONE	BIT(1)
#define		STATUS0_COMP_REG_UPDATE1_DONE	BIT(2)
#define		STATUS0_COMP_REG_UPDATE2_DONE	BIT(3)
#define		STATUS0_COMP_REG_UPDATE3_DONE	BIT(4)
#define		STATUS0_COMP_REG_UPDATE_DONE(n)	BIT((n) + 1)
#define		STATUS0_COMP0_BUF_DONE		BIT(5)
#define		STATUS0_COMP1_BUF_DONE		BIT(6)
#define		STATUS0_COMP2_BUF_DONE		BIT(7)
#define		STATUS0_COMP3_BUF_DONE		BIT(8)
#define		STATUS0_COMP4_BUF_DONE		BIT(9)
#define		STATUS0_COMP5_BUF_DONE		BIT(10)
#define		STATUS0_COMP_BUF_DONE(n)	BIT((n) + 5)
#define		STATUS0_COMP_ERROR		BIT(11)
#define		STATUS0_COMP_OVERWRITE		BIT(12)
#define		STATUS0_OVERFLOW		BIT(13)
#define		STATUS0_VIOLATION		BIT(14)
/* WM_CLIENT_BUF_DONE defined for buffers 0:19 */
#define		STATUS1_WM_CLIENT_BUF_DONE(n)		BIT(n)
#define		STATUS1_EARLY_DONE			BIT(24)
#define		STATUS2_DUAL_COMP0_BUF_DONE		BIT(0)
#define		STATUS2_DUAL_COMP1_BUF_DONE		BIT(1)
#define		STATUS2_DUAL_COMP2_BUF_DONE		BIT(2)
#define		STATUS2_DUAL_COMP3_BUF_DONE		BIT(3)
#define		STATUS2_DUAL_COMP4_BUF_DONE		BIT(4)
#define		STATUS2_DUAL_COMP5_BUF_DONE		BIT(5)
#define		STATUS2_DUAL_COMP_BUF_DONE(n)		BIT(n)
#define		STATUS2_DUAL_COMP_ERROR			BIT(6)
#define		STATUS2_DUAL_COMP_OVERWRITE		BIT(7)

#define VFE_BUS_IRQ_CLEAR_GLOBAL		(0x2068)
#define VFE_BUS_COMP_ERROR_STATUS		(0x206c)
#define VFE_BUS_COMP_OVERWRITE_STATUS		(0x2070)

#define VFE_BUS_DEBUG_STATUS_0			(0x2270)
#define VFE_BUS_WM_DEBUG_STATUS_CFG		(0x226c)
#define		DEBUG_STATUS_CFG_STATUS0(n)	BIT(n)
#define		DEBUG_STATUS_CFG_STATUS1(n)	BIT(8 + (n))

#define VFE_BUS_WM_ADDR_SYNC_CFG		(0x207c)
#define		WM_ADDR_SYNC_GROUP0_SLAVE	BIT(0)
#define		WM_ADDR_SYNC_GROUP0_PEER	BIT(8)

#define VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER	(0x2080)
#define VFE_BUS_WM_ADDR_SYNC_NO_SYNC		(0x2084)
#define		WM_ADDR_NO_SYNC_DEFAULT_VAL \
				GENMASK(VFE_175_BUS_WM_COUNT - 1, 0)
#define VFE_BUS_WM_ADDR_SYNC_MASK_0		(0x2088)

#define VFE_BUS_WM_CGC_OVERRIDE			(0x200c)
#define		WM_CGC_OVERRIDE_ALL		(0xFFFFF)
#define VFE_BUS_COMPOSITE_MASK(n)		(0x2010 + (n) * 4)
#define VFE_175_COMPOSITE_IRQS			GENMASK(10, 5)
#define VFE_175_PIXEL_IRQS			(GENMASK(VFE_175_BUS_WM_COUNT - 1, 3) & \
						 ~BIT(VFE_175_CAMIF_RAW_WM))

#define VFE_BUS_WM_TEST_BUS_CTRL		(0x211c)

#define VFE_BUS_WM_STATUS0(n)			(0x2200 + (n) * 0x100)
#define VFE_BUS_WM_STATUS1(n)			(0x2204 + (n) * 0x100)
#define VFE_BUS_WM_CFG(n)			(0x2208 + (n) * 0x100)
#define		WM_CFG_EN			(0)
#define		WM_CFG_MODE			(1)
#define			MODE_QCOM_PLAIN	(0)
#define			MODE_MIPI_RAW	(1)
#define		WM_CFG_VIRTUALFRAME		(2)
#define VFE_BUS_WM_HEADER_ADDR(n)		(0x220c + (n) * 0x100)
#define VFE_BUS_WM_HEADER_CFG(n)		(0x2210 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR(n)		(0x2214 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR_OFFSET(n)		(0x2218 + (n) * 0x100)
#define VFE_BUS_WM_BUFFER_WIDTH_CFG(n)		(0x221c + (n) * 0x100)
#define		WM_BUFFER_DEFAULT_WIDTH		(0xFF01)

#define VFE_BUS_WM_BUFFER_HEIGHT_CFG(n)		(0x2220 + (n) * 0x100)
#define VFE_BUS_WM_PACKER_CFG(n)		(0x2224 + (n) * 0x100)
#define		WM_PACKER_PLAIN16_10		(0x2)
#define		WM_PACKER_PLAIN16_16		(0x5)
#define		WM_PACKER_PLAIN64		(0xa)
#define		WM_PACKER_TP10			(0xb)
#define		WM_PACKER_YUV420		(0xe)
#define		WM_PACKER_YUV420_SWAP		(0xf)
#define		WM_PACKER_LSB			BIT(4)

#define VFE_BUS_WM_STRIDE(n)			(0x2228 + (n) * 0x100)
#define		WM_STRIDE_DEFAULT_STRIDE	(0xFF01)
#define VFE_BUS_WM_UBWC_TILE(n)			(0x222c + (n) * 0x100)
#define VFE_BUS_WM_UBWC_H_INIT(n)		(0x2230 + (n) * 0x100)
#define VFE_BUS_WM_UBWC_V_INIT(n)		(0x2234 + (n) * 0x100)
#define VFE_BUS_WM_UBWC_META_ADDR(n)		(0x2238 + (n) * 0x100)
#define VFE_BUS_WM_UBWC_META_OFF(n)		(0x223c + (n) * 0x100)
#define VFE_BUS_WM_UBWC_META_STRIDE(n)		(0x2240 + (n) * 0x100)
#define VFE_BUS_WM_UBWC_MODE(n)			(0x2244 + (n) * 0x100)
#define VFE_BUS_WM_UBWC_BW_LIMIT(n)		(0x22a0 + (n) * 0x100)
#define VFE_BUS_WM_UBWC_LOSS_CFG(n)		(0x22a4 + (n) * 0x100)

#define VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(n)	(0x2248 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(n)	(0x224c + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PERIOD(n)		(0x2250 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PATTERN(n)		(0x2254 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INC(n)			(0x2258 + (n) * 0x100)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	u32 reset_bits = GLOBAL_RESET_CMD_CORE		|
			 GLOBAL_RESET_CMD_CAMIF		|
			 GLOBAL_RESET_CMD_BUS		|
			 GLOBAL_RESET_CMD_BUS_BDG	|
			 GLOBAL_RESET_CMD_REGISTER	|
			 GLOBAL_RESET_CMD_TESTGEN	|
			 GLOBAL_RESET_CMD_DSP		|
			 GLOBAL_RESET_CMD_IDLE_CGC	|
			 GLOBAL_RESET_CMD_RDI0		|
			 GLOBAL_RESET_CMD_RDI1		|
			 GLOBAL_RESET_CMD_RDI2		|
			 GLOBAL_RESET_CMD_RDI3;

	guard(spinlock_irqsave)(&vfe->output_lock);
	vfe->reg_update = 0;
	writel_relaxed(BIT(31), vfe->base + VFE_IRQ_MASK_0);

	/* Make sure IRQ mask has been written before resetting */
	wmb();

	writel_relaxed(reset_bits, vfe->base + VFE_GLOBAL_RESET_CMD);
}

static void vfe_camif_start(struct vfe_device *vfe, struct vfe_line *line)
{
	const struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	const struct csid_ipp_split *split = &vfe->camss->csid[vfe->id].ipp_split;
	u32 cfg = VFE_CAMIF_CFG_VFE_OUTPUT_EN | VFE_CAMIF_CFG_BUS_OUTPUT_EN;
	u32 last_line = sink->height - 1;
	u32 pattern;

	switch (sink->code) {
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		pattern = CFG_PIXEL_PATTERN_RGGB;
		break;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
		pattern = CFG_PIXEL_PATTERN_GRBG;
		break;
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		pattern = CFG_PIXEL_PATTERN_GBRG;
		break;
	default:
		pattern = CFG_PIXEL_PATTERN_BGGR;
		break;
	}

	if (split->sync == CSID_IPP_SYNC_SLAVE)
		pattern |= CFG_EXTERNAL_REG_UPDATE_EN;
	writel_relaxed(pattern, vfe->base + VFE_CORE_CFG);
	/* Keep the Titan 175 statistics clocks running across CAMIF updates. */
	writel_relaxed(U32_MAX, vfe->base + VFE_CGC_OVERRIDE_STATS);
	if (!vfe_175_camif_has_chroma(line)) {
		u32 last_pixel = sink->width - 1;

		if (split->sync != CSID_IPP_SYNC_NONE)
			last_pixel = split->last_pixel - split->first_pixel;
		writel_relaxed(VFE_RAW_DUMP_CAMIF, vfe->base + VFE_RAW_DUMP_CFG);
		vfe_reg_set(vfe, VFE_MODULE_ZOOM_EN, VFE_ZOOM_PIXEL_RAW_DUMP_EN);
		writel_relaxed(last_pixel, vfe->base + VFE_CAMIF_RAW_CROP_WIDTH);
		writel_relaxed(last_line, vfe->base + VFE_CAMIF_RAW_CROP_HEIGHT);
		cfg |= VFE_CAMIF_CFG_RAW_CROP_EN;
	} else {
		/* CamX may start CAMIF several SOFs before the first buffer. */
		writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
	}
	writel_relaxed(1, vfe->base + VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed((last_line * 2 / 3) << 16 | min(last_line, 20U),
		       vfe->base + VFE_CAMIF_EPOCH_IRQ);
	writel_relaxed(VFE_CAMIF_CLEAR_STATUS, vfe->base + VFE_CAMIF_CMD);
	writel_relaxed(cfg, vfe->base + VFE_CAMIF_CFG);
}

void vfe_175_raw_flush_halt(struct vfe_line *line, bool enable)
{
	struct vfe_device *vfe = to_vfe(line);

	writel_relaxed(enable ? VFE_ISP_FLUSH_HALT_CAMIF : 0,
		       vfe->base + VFE_ISP_FLUSH_HALT_CFG);
}

void vfe_175_sof_irq(struct vfe_line *line, bool enable)
{
	struct vfe_device *vfe = to_vfe(line);
	bool pix = line->id == VFE_LINE_PIX;
	u32 reg = pix ? VFE_IRQ_MASK_0 : VFE_IRQ_MASK_1;
	u32 sof = pix ? MASK_0_CAMIF_SOF : MASK_1_RDI_SOF(line->id);
	u32 mask = readl_relaxed(vfe->base + reg);

	if (enable)
		mask |= sof;
	else
		mask &= ~sof;
	writel_relaxed(mask, vfe->base + reg);
}

static const struct vfe_175_aux_output *vfe_175_aux_wm(const struct vfe_line *line,
								u8 wm)
{
	unsigned int i;

	for (i = 0; i < line->num_aux; i++)
		if (line->aux[i].wm == wm)
			return &line->aux[i];

	return NULL;
}

static u32 vfe_camif_wm_width(const struct vfe_line *line,
			     const struct vfe_175_aux_output *aux)
{
	u32 width = line->video_out.active_fmt.fmt.pix_mp.width;

	if (aux) {
		switch (aux->type) {
		case VFE_175_AUX_DOWNSCALE:
			return ALIGN(aux->width * 4, 16);
		case VFE_175_AUX_FD_YUV:
		case VFE_175_AUX_FD_VU:
			return aux->width;
		default:
			return 0;
		}
	}

	if (!vfe_175_camif_has_chroma(line))
		return width * 2;
	if (line->camif_ubwc.format == VFE_175_UBWC_TP10)
		return DIV_ROUND_UP(width, 48) * 64;
	if (line->camif_ubwc.format == VFE_175_UBWC_NV12_4R)
		return ALIGN(width, 64);
	if (line->camif_ubwc.format == VFE_175_UBWC_NV12)
		return ALIGN(width, 32);
	return width;
}

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	const struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;
	const struct vfe_175_aux_output *aux = vfe_175_aux_wm(line, wm);
	u32 val;

	/*Set Debug Registers*/
	val = DEBUG_STATUS_CFG_STATUS0(1) |
	      DEBUG_STATUS_CFG_STATUS0(7);
	writel_relaxed(val, vfe->base + VFE_BUS_WM_DEBUG_STATUS_CFG);

	/* BUS_WM_INPUT_IF_ADDR_SYNC_FRAME_HEADER */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER);

	/* no clock gating at bus input */
	val = WM_CGC_OVERRIDE_ALL;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CGC_OVERRIDE);

	writel_relaxed(0x0, vfe->base + VFE_BUS_WM_TEST_BUS_CTRL);

	if (!vfe->res->camif_wm)
		writel_relaxed(WM_ADDR_NO_SYNC_DEFAULT_VAL,
			       vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);

	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));

	if (aux) {
		u32 height = 0, packer = 0;

		switch (aux->type) {
		case VFE_175_AUX_DOWNSCALE:
			height = aux->height / 2;
			break;
		case VFE_175_AUX_STATS16:
			packer = WM_PACKER_PLAIN16_16;
			break;
		case VFE_175_AUX_STATS64:
			packer = WM_PACKER_PLAIN64;
			break;
		case VFE_175_AUX_FD_YUV:
		case VFE_175_AUX_FD_VU:
			packer = aux->type == VFE_175_AUX_FD_VU ?
				 WM_PACKER_YUV420_SWAP : WM_PACKER_YUV420;
			height = aux->height;
			break;
		}
		writel_relaxed(vfe_camif_wm_width(line, aux),
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(height, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(packer, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
	} else if (vfe_175_camif_has_chroma(line)) {
		bool chroma = wm == line->output.wm_idx[1];
		u32 packer = WM_PACKER_YUV420;

		if (!chroma)
			vfe_camif_start(vfe, line);
		else if (pix->pixelformat == V4L2_PIX_FMT_NV21M)
			packer = WM_PACKER_YUV420_SWAP;
		if (line->camif_ubwc.format == VFE_175_UBWC_TP10)
			packer = WM_PACKER_TP10;
		writel_relaxed(vfe_camif_wm_width(line, NULL),
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(chroma ? pix->height / 2 : pix->height,
			       vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(packer, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_MODE(wm));
	} else if (vfe_line_is_camif_raw(line)) {
		vfe_camif_start(vfe, line);
		writel_relaxed(vfe_camif_wm_width(line, NULL),
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(pix->height, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(WM_PACKER_PLAIN16_10 | WM_PACKER_LSB,
			       vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(pix->plane_fmt[0].bytesperline,
			       vfe->base + VFE_BUS_WM_STRIDE(wm));
	} else if (line->camx_rdi_unpack) {
		writel_relaxed(pix->width * 2, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(pix->height, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(WM_PACKER_LSB, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(pix->plane_fmt[0].bytesperline, vfe->base + VFE_BUS_WM_STRIDE(wm));
	} else {
		writel_relaxed(WM_BUFFER_DEFAULT_WIDTH,
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(WM_STRIDE_DEFAULT_STRIDE, vfe->base + VFE_BUS_WM_STRIDE(wm));
	}

	writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
}

static void vfe_175_sync_addresses(struct vfe_device *vfe, u32 mask)
{
	const struct csid_ipp_split *split = &vfe->camss->csid[vfe->id].ipp_split;
	u32 cfg = 0;

	if (mask) {
		cfg = WM_ADDR_SYNC_GROUP0_PEER;
		if (split->sync == CSID_IPP_SYNC_SLAVE)
			cfg |= WM_ADDR_SYNC_GROUP0_SLAVE;
	}

	writel_relaxed(mask, vfe->base + VFE_BUS_WM_ADDR_SYNC_MASK_0);
	writel_relaxed(cfg, vfe->base + VFE_BUS_WM_ADDR_SYNC_CFG);
	writel_relaxed(WM_ADDR_NO_SYNC_DEFAULT_VAL & ~mask,
		       vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);
}

static void vfe_175_set_pixel_irqs(struct vfe_device *vfe, u8 groups, u32 clients)
{
	u32 mask = readl_relaxed(vfe->base + VFE_BUS_IRQ_MASK(0));

	mask &= ~VFE_175_COMPOSITE_IRQS;
	mask |= FIELD_PREP(VFE_175_COMPOSITE_IRQS, groups);
	writel_relaxed(mask, vfe->base + VFE_BUS_IRQ_MASK(0));
	mask = readl_relaxed(vfe->base + VFE_BUS_IRQ_MASK(1));
	mask &= ~VFE_175_PIXEL_IRQS;
	writel_relaxed(mask | clients, vfe->base + VFE_BUS_IRQ_MASK(1));
}

static void vfe_175_select_wms(struct vfe_device *vfe, struct vfe_line *line,
			       unsigned long mask, const struct camss_buffer *buf)
{
	u32 composites[VFE_175_COMP_COUNT] = {};
	u32 clients = 0, batch_wms = 0, sync_mask = 0;
	bool split;
	unsigned int i;

	if (!vfe->res->camif_wm && !line->video_out.camx_reserved)
		return;
	if (line->video_out.camx_reserved && vfe->res->camif_wm)
		memset(&vfe->camx_irq, 0, sizeof(vfe->camx_irq));
	for_each_set_bit(i, &mask, line->output.wm_num) {
		unsigned int wm = line->output.wm_idx[i];
		bool batch = buf->batch_mask & BIT(i);
		u8 subsample = batch ? buf->hfr_period : 0;
		u8 skip = batch ? 0 : buf->hfr_period;

		if (batch)
			batch_wms |= BIT(wm);
		if (line->camx_sync_mask & BIT(i))
			sync_mask |= BIT(wm);
		if (buf->hfr_period) {
			writel_relaxed(skip, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
			writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));
			writel_relaxed(subsample, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
			writel_relaxed(BIT(subsample),
				       vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
		}
	}
	if (!vfe_line_is_camif_raw(line)) {
		line->rdi_frame_inc = buf->frame_inc;
		line->rdi_batch_addresses = batch_wms ? buf->hfr_period + 1 : 1;
		return;
	}
	/* Pair address consumption while retaining local DMA completion IRQs. */
	split = vfe->camss->csid[vfe->id].ipp_split.sync != CSID_IPP_SYNC_NONE;
	if (split)
		vfe_175_sync_addresses(vfe, sync_mask);
	if (!vfe_175_camif_has_chroma(line))
		return;

	for_each_set_bit(i, &mask, line->output.wm_num) {
		unsigned int wm = line->output.wm_idx[i];
		u8 group = line->camx_comp_group[i];

		/* Split and high-speed streams retain their cadence groups. */
		if (split || buf->hfr_period || !line->video_out.camx_reserved)
			group = batch_wms & BIT(wm) ? 2 : 1;
		if (group)
			composites[group - 1] |= BIT(wm);
		else
			clients |= BIT(wm);
	}
	line->output.comp_pending = 0;
	for (i = 0; i < ARRAY_SIZE(composites); i++) {
		writel_relaxed(composites[i], vfe->base + VFE_BUS_COMPOSITE_MASK(i));
		if (composites[i])
			line->output.comp_pending |= BIT(i);
	}
	line->output.wm_pending = clients;
	vfe_175_set_pixel_irqs(vfe, line->output.comp_pending, clients);
	writel_relaxed(buf->stats_mask, vfe->base + VFE_MODULE_STATS_EN);
}

static void vfe_wm_stop(struct vfe_device *vfe, u8 wm)
{
	/* The luma writer is stopped first when a processed output drains. */
	if (vfe->res->camif_wm && (wm == VFE_175_FULL_LUMA_WM || wm == VFE_175_DISPLAY_LUMA_WM))
		writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_write_ubwc(struct vfe_device *vfe, u8 wm, u32 addr,
			      enum vfe_175_ubwc_format format,
			      const struct vfe_175_ubwc_plane *plane,
			      const struct vfe_175_stripe *stripe)
{
	u32 bw_limit = 0;

	if (format == VFE_175_UBWC_TP10)
		bw_limit = 0x11;
	else if (format == VFE_175_UBWC_NV12_4R)
		bw_limit = 0x17;
	writel_relaxed(stripe->width ? stripe->tile : plane->tile,
		       vfe->base + VFE_BUS_WM_UBWC_TILE(wm));
	writel_relaxed(stripe->width ? stripe->offset : 0,
		       vfe->base + VFE_BUS_WM_UBWC_H_INIT(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_V_INIT(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_META_OFF(wm));
	writel_relaxed(plane->metadata_stride, vfe->base + VFE_BUS_WM_UBWC_META_STRIDE(wm));
	writel_relaxed(plane->loss_config, vfe->base + VFE_BUS_WM_UBWC_LOSS_CFG(wm));
	writel_relaxed(bw_limit, vfe->base + VFE_BUS_WM_UBWC_BW_LIMIT(wm));
	writel_relaxed(addr, vfe->base + VFE_BUS_WM_UBWC_META_ADDR(wm));
	writel_relaxed(plane->mode, vfe->base + VFE_BUS_WM_UBWC_MODE(wm));
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	const struct vfe_175_aux_output *aux = vfe_175_aux_wm(line, wm);
	const struct vfe_175_stripe *stripe = NULL;
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 stride = pix->plane_fmt[0].bytesperline;
	u32 frame_size = stride * pix->height;
	u32 cfg = BIT(WM_CFG_EN);
	unsigned int index, addresses = 1;

	if (aux) {
		stripe = &line->camx_stripes[2 + (aux - line->aux)];
		if (aux->type == VFE_175_AUX_STATS16 || aux->type == VFE_175_AUX_STATS64)
			cfg |= MODE_MIPI_RAW << WM_CFG_MODE;
		writel_relaxed(aux->plane.stride, vfe->base + VFE_BUS_WM_STRIDE(wm));
		frame_size = aux->plane.size;
	} else if (vfe_175_camif_has_chroma(line)) {
		unsigned int i = wm == line->output.wm_idx[1];
		const struct vfe_175_plane_layout *plane = &line->camif_planes[i];

		stripe = &line->camx_stripes[i];
		if (line->camif_ubwc.format) {
			const struct vfe_175_ubwc_plane *ubwc = &line->camif_ubwc.plane[i];

			vfe_wm_write_ubwc(vfe, wm, addr, line->camif_ubwc.format, ubwc, stripe);
			addr += ubwc->metadata_size;
		}
		writel_relaxed(plane->stride, vfe->base + VFE_BUS_WM_STRIDE(wm));
		frame_size = plane->size;
	} else if (vfe_line_is_camif_raw(line)) {
		stripe = &line->camx_stripes[0];
	} else {
		if (!line->camx_rdi_unpack)
			cfg |= MODE_MIPI_RAW << WM_CFG_MODE;
		if (line->rdi_frame_inc)
			frame_size = line->rdi_frame_inc;
		else if (line->camx_rdi_payload)
			frame_size = line->camx_rdi_payload;
		addresses = max(1U, line->rdi_batch_addresses);
	}

	if (stripe && vfe->camss->csid[vfe->id].ipp_split.sync != CSID_IPP_SYNC_NONE) {
		writel_relaxed(stripe->width ?: vfe_camif_wm_width(line, aux),
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		if (stripe->width && (aux || !line->camif_ubwc.format))
			addr += stripe->offset;
	}
	for (index = 0; index < addresses; index++)
		writel_relaxed(addr + index * frame_size, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	writel_relaxed(frame_size, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
	/* Load the first buffer before enabling DMA. */
	writel(cfg, vfe->base + VFE_BUS_WM_CFG(wm));
}

static u32 vfe_reg_update_mask(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	if (vfe_line_is_camif_raw(&vfe->line[line_id]))
		return REG_UPDATE_CAMIF;

	return REG_UPDATE_RDI(line_id);
}

void vfe_175_reg_update_paths(struct vfe_device *vfe, unsigned long paths)
{
	unsigned int i;

	for_each_set_bit(i, &paths, VFE_LINE_NUM_MAX)
		vfe->reg_update |= vfe_reg_update_mask(vfe, i);

	/* Enforce ordering between previous reg writes and reg update */
	wmb();

	writel_relaxed(vfe->reg_update, vfe->base + VFE_REG_UPDATE_CMD);

	/* Enforce ordering between reg update and subsequent reg writes */
	wmb();
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe_175_reg_update_paths(vfe, BIT(line_id));
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe,
					enum vfe_line_id line_id)
{
	vfe->reg_update &= ~vfe_reg_update_mask(vfe, line_id);
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	if (vfe->res->camif_wm) {
		vfe_175_sync_addresses(vfe, 0);
		writel_relaxed(MASK_0_RESET_ACK | MASK_0_BUS_IRQ | MASK_0_CAMIF_REG_UPDATE |
			       MASK_0_RDI_REG_UPDATE(0) | MASK_0_RDI_REG_UPDATE(1) |
			       MASK_0_RDI_REG_UPDATE(2), vfe->base + VFE_IRQ_MASK_0);
		writel_relaxed(0, vfe->base + VFE_IRQ_MASK_1);
		writel_relaxed(0, vfe->base + VFE_BUS_IRQ_MASK(0));
		writel_relaxed(GENMASK(2, 0) | BIT(vfe->res->camif_wm),
			       vfe->base + VFE_BUS_IRQ_MASK(1));
		writel_relaxed(0, vfe->base + VFE_BUS_IRQ_MASK(2));
		return;
	}

	vfe_reg_set(vfe, VFE_IRQ_MASK_0, ~0u);
	vfe_reg_set(vfe, VFE_IRQ_MASK_1, ~0u);

	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(0));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(1));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(2));
}

static void vfe_175_clear_irq(struct vfe_device *vfe)
{
	unsigned int i;

	writel_relaxed(~0u, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(~0u, vfe->base + VFE_IRQ_CLEAR_1);
	for (i = 0; i < 3; i++)
		writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_CLEAR(i));

	/* Clear the individual sources before clearing the interrupt lines. */
	wmb();
	writel_relaxed(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);
	writel(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

int vfe_175_quiesce_rdi(struct vfe_device *vfe, unsigned long paths)
{
	unsigned int i;
	int ret;

	guard(mutex)(&vfe->stream_lock);
	if (vfe->stream_count != hweight_long(paths))
		return -EBUSY;

	for_each_set_bit(i, &paths, VFE_LINE_PIX)
		vfe_disable_output_v2(&vfe->line[i]);
	synchronize_irq(vfe->irq);
	scoped_guard(spinlock_irqsave, &vfe->output_lock)
		vfe_175_clear_irq(vfe);

	ret = vfe_reset(vfe);
	if (ret)
		return ret;
	synchronize_irq(vfe->irq);

	guard(spinlock_irqsave)(&vfe->output_lock);
	vfe_175_clear_irq(vfe);
	vfe_enable_irq_common(vfe);
	for_each_set_bit(i, &paths, VFE_LINE_PIX)
		vfe->line[i].output.state = VFE_OUTPUT_RESERVED;

	return 0;
}

static void vfe_isr_halt_ack(struct vfe_device *vfe)
{
	complete(&vfe->halt_complete);
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *status0, u32 *status1)
{
	*status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	*status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(*status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(*status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* Enforce ordering between IRQ Clear and Global IRQ Clear */
	wmb();
	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation = readl_relaxed(vfe->base + VFE_VIOLATION_STATUS);

	pr_err_ratelimited("VFE: violation = 0x%08x\n", violation);
}

/* Save transient IRQ bits until a processed frame misses two whole periods. */
static void vfe_175_track_frame(struct vfe_device *vfe, u32 status0, u32 status1, const u32 *bus)
{
	const struct vfe_line *pix = &vfe->line[VFE_LINE_PIX];
	const struct vfe_output *output = &pix->output;
	u32 paths = 0, pending = output->wm_pending;
	unsigned int i, period = 0;

	if (!pix->camx_ife || !vfe_175_camif_has_chroma(pix))
		return;
	vfe->camx_irq.top[0] |= status0;
	vfe->camx_irq.top[1] |= status1;
	for (i = 0; i < ARRAY_SIZE(vfe->camx_irq.bus); i++)
		vfe->camx_irq.bus[i] |= bus[i];
	if (!(status0 & STATUS_0_CAMIF_SOF))
		return;

	for (i = VFE_LINE_RDI0; i <= VFE_LINE_PIX; i++) {
		const struct vfe_output *out = &vfe->line[i].output;

		if (out->state != VFE_OUTPUT_ON || !out->buf[0] || !out->buf[0]->done)
			continue;
		paths |= BIT(i);
		period = out->buf[0]->hfr_period;
	}
	if (!paths || vfe->camx_irq.sofs >= period + 3)
		return;
	if (++vfe->camx_irq.sofs < period + 3)
		return;
	for (i = 0; i < VFE_175_COMP_COUNT; i++)
		if (output->comp_pending & BIT(i))
			pending |= readl_relaxed(vfe->base + VFE_BUS_COMPOSITE_MASK(i));

	dev_warn_ratelimited(vfe->camss->dev,
			     "VFE%u stalled frame pix_seq=%u paths=%#x groups=%#x writers=%#x top=%#x/%#x bus=%#x/%#x/%#x violation=%#x comp_err=%#x overwrite=%#x stats=%#x zoom=%#x\n",
			     vfe->id, output->sequence, paths, output->comp_pending, pending,
			     vfe->camx_irq.top[0], vfe->camx_irq.top[1], vfe->camx_irq.bus[0],
			     vfe->camx_irq.bus[1], vfe->camx_irq.bus[2],
			     readl_relaxed(vfe->base + VFE_VIOLATION_STATUS),
			     readl_relaxed(vfe->base + VFE_BUS_COMP_ERROR_STATUS),
			     readl_relaxed(vfe->base + VFE_BUS_COMP_OVERWRITE_STATUS),
			     readl_relaxed(vfe->base + VFE_MODULE_STATS_EN),
			     readl_relaxed(vfe->base + VFE_MODULE_ZOOM_EN));
}

/*
 * vfe_isr - VFE module interrupt handler
 * @irq: Interrupt line
 * @dev: VFE device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 vfe_bus_status[3] = {};
	u32 status0, status1;
	bool bus_irq;
	int i, wm;

	scoped_guard(spinlock, &vfe->output_lock) {
		status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
		status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);
		bus_irq = status0 & MASK_0_BUS_IRQ;

		writel_relaxed(status0, vfe->base + VFE_IRQ_CLEAR_0);
		writel_relaxed(status1, vfe->base + VFE_IRQ_CLEAR_1);

		if (bus_irq) {
			for (i = 0; i < ARRAY_SIZE(vfe_bus_status); i++) {
				vfe_bus_status[i] =
					readl_relaxed(vfe->base + VFE_BUS_IRQ_STATUS(i));
				writel_relaxed(vfe_bus_status[i],
					       vfe->base + VFE_BUS_IRQ_CLEAR(i));
			}
		}

		/* Enforce ordering between IRQ reading and interpretation */
		wmb();

		writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
		if (bus_irq)
			writel_relaxed(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);

		if (vfe->res->camif_wm && (vfe_bus_status[0] & STATUS0_VIOLATION)) {
			u32 debug = readl(vfe->base + VFE_BUS_DEBUG_STATUS_0);

			dev_warn_ratelimited(vfe->camss->dev,
					     "VFE%u bus violation bus0=%#x debug_status_0=%#x\n",
					     vfe->id, vfe_bus_status[0], debug);
		}
		if (vfe->res->camif_wm)
			vfe_175_track_frame(vfe, status0, status1, vfe_bus_status);

		if (vfe->camx_rdi) {
			u32 sof = FIELD_GET(STATUS_1_RDI_SOFS, status1);
			u32 updated = FIELD_GET(STATUS_0_RDI_REG_UPDATES, status0);

			vfe_bus_status[1] = camss_camx_ife_rdi_irq(vfe, sof, updated,
								   vfe_bus_status[1]);
		}
	}

	if (status0 & STATUS_0_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	if (vfe->res->camif_wm) {
		const struct vfe_line *line = &vfe->line[VFE_LINE_PIX];

		if (status0 & STATUS_0_CAMIF_SOF)
			vfe->isr_ops.sof(vfe, VFE_LINE_PIX);
		if (status0 & STATUS_0_CAMIF_REG_UPDATE)
			vfe->isr_ops.reg_update(vfe, VFE_LINE_PIX);

		for (i = VFE_LINE_RDI0; i < VFE_LINE_PIX; i++) {
			if (status1 & STATUS_1_RDI_SOF(i))
				vfe->isr_ops.sof(vfe, i);
			if (status0 & STATUS_0_RDI_REG_UPDATE(i))
				vfe->isr_ops.reg_update(vfe, i);
		}

		if (!bus_irq && !vfe_bus_status[1])
			return IRQ_HANDLED;

		if (vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(vfe->res->camif_wm))
			vfe_buf_done(vfe, vfe->res->camif_wm);
		if (vfe_175_camif_has_chroma(line)) {
			u8 groups = FIELD_GET(VFE_175_COMPOSITE_IRQS, vfe_bus_status[0]);
			u32 clients = vfe_bus_status[1] & VFE_175_PIXEL_IRQS;

			wm = line->camif_output == VFE_175_CAMIF_FULL ?
			     VFE_175_FULL_LUMA_WM : VFE_175_DISPLAY_LUMA_WM;
			if (groups || clients)
				vfe_buf_comp_done(vfe, wm, groups, clients);
		}

		for (wm = VFE_LINE_RDI0; wm < VFE_LINE_PIX; wm++)
			if (vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(wm))
				vfe_buf_done(vfe, wm);

		return IRQ_HANDLED;
	}

	for (i = VFE_LINE_RDI0; i < vfe->res->line_num; i++)
		if (status0 & STATUS_0_RDI_REG_UPDATE(i))
			vfe->isr_ops.reg_update(vfe, i);

	for (i = VFE_LINE_RDI0; i < vfe->res->line_num; i++)
		if (status1 & STATUS_1_RDI_SOF(i))
			vfe->isr_ops.sof(vfe, i);

	if (!bus_irq && !vfe_bus_status[1])
		return IRQ_HANDLED;

	for (i = 0; i < MSM_VFE_COMPOSITE_IRQ_NUM; i++)
		if (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(i))
			vfe->isr_ops.comp_done(vfe, i);

	for (wm = 0; wm < MSM_VFE_IMAGE_MASTERS_NUM; wm++)
		if (vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(wm))
			vfe->isr_ops.wm_done(vfe, wm);

	return IRQ_HANDLED;
}

/*
 * vfe_halt - Trigger halt on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_halt(struct vfe_device *vfe)
{
	/* rely on vfe_disable_output() to stop the VFE */
	return 0;
}

static int vfe_disable_17x(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	int ret = vfe_disable(line);

	/* A completion may have dropped output_lock before returning its buffer. */
	synchronize_irq(vfe->irq);
	if (vfe_line_is_camif_raw(line)) {
		u32 zoom = readl_relaxed(vfe->base + VFE_MODULE_ZOOM_EN);

		writel_relaxed(zoom & ~VFE_ZOOM_PIXEL_RAW_DUMP_EN,
			       vfe->base + VFE_MODULE_ZOOM_EN);
		vfe_175_sync_addresses(vfe, 0);
		if (vfe_175_camif_has_chroma(line)) {
			unsigned int i;

			vfe_175_set_pixel_irqs(vfe, 0, 0);
			for (i = 0; i < VFE_175_COMP_COUNT; i++)
				writel_relaxed(0, vfe->base + VFE_BUS_COMPOSITE_MASK(i));
			writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
		}
	}

	return ret;
}

/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	int ret;

	mutex_lock(&vfe->stream_lock);

	if (!vfe->stream_count)
		vfe_enable_irq_common(vfe);

	vfe->stream_count++;

	mutex_unlock(&vfe->stream_lock);

	ret = vfe_get_output_v2(line);
	if (ret < 0)
		goto error_get_output;

	ret = vfe_enable_output_v2(line, false);
	if (ret < 0)
		goto error_enable_output;

	vfe->was_streaming = 1;

	return 0;

error_enable_output:
	vfe_put_output(line);

error_get_output:
	mutex_lock(&vfe->stream_lock);

	vfe->stream_count--;

	mutex_unlock(&vfe->stream_lock);

	return ret;
}

/*
 * vfe_isr_sof - Process start of frame interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_sof(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	camss_camx_ife_capture_sof(&vfe->line[line_id]);
}

/*
 * vfe_isr_reg_update - Process reg update interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct vfe_output *output;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update_clear(vfe, line_id);

	output = &vfe->line[line_id].output;

	if (output->wait_reg_update) {
		output->wait_reg_update = 0;
		complete(&output->reg_update);
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/*
 * vfe_isr_wm_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
static void vfe_isr_wm_done(struct vfe_device *vfe, u8 wm)
{
	vfe_buf_done(vfe, wm);
}

static const struct vfe_isr_ops vfe_isr_ops_170 = {
	.reset_ack = vfe_isr_reset_ack,
	.halt_ack = vfe_isr_halt_ack,
	.reg_update = vfe_isr_reg_update,
	.sof = vfe_isr_sof,
	.comp_done = vfe_isr_comp_done,
	.wm_done = vfe_isr_wm_done,
};

static const struct camss_video_ops vfe_video_ops_170 = {
	.queue_buffer = vfe_queue_buffer_v2,
	.flush_buffers = vfe_flush_buffers,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->isr_ops = vfe_isr_ops_170;
	vfe->video_ops = vfe_video_ops_170;
}

const struct vfe_hw_ops vfe_ops_170 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_disable_17x,
	.vfe_enable = vfe_enable,
	.vfe_halt = vfe_halt,
	.violation_read = vfe_violation_read,
	.vfe_wm_start = vfe_wm_start,
	.vfe_wm_stop = vfe_wm_stop,
	.vfe_select_wms = vfe_175_select_wms,
	.vfe_wm_update = vfe_wm_update,
};
