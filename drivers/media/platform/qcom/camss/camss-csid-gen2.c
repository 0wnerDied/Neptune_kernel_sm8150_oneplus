// SPDX-License-Identifier: GPL-2.0
/*
 * camss-csid-4-7.c
 *
 * Qualcomm MSM Camera Subsystem - CSID (CSI Decoder) Module
 *
 * Copyright (C) 2020 Linaro Ltd.
 */
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/of.h>

#include "camss-csid.h"
#include "camss-csid-gen2.h"
#include "camss.h"

/* The CSID 2 IP-block is different from the others,
 * and is of a bare-bones Lite version, with no PIX
 * interface support. As a result of that it has an
 * alternate register layout.
 */

#define CSID_RST_STROBES	0x10
#define		RST_STROBES	0

#define CSID_CSI2_RX_IRQ_STATUS	0x20
#define	CSID_CSI2_RX_IRQ_MASK	0x24
#define CSID_CSI2_RX_IRQ_CLEAR	0x28

#define CSID_IPP_IRQ_STATUS	0x30
#define CSID_IPP_IRQ_MASK	0x34
#define CSID_IPP_IRQ_CLEAR	0x38
#define		IPP_IRQ_FIFO_OVERFLOW	BIT(2)

#define CSID_CSI2_RDIN_IRQ_STATUS(rdi)		((csid_is_lite(csid) ? 0x30 : 0x40) \
						 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_MASK(rdi)		((csid_is_lite(csid) ? 0x34 : 0x44) \
						 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_CLEAR(rdi)		((csid_is_lite(csid) ? 0x38 : 0x48) \
						 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_SET(rdi)		((csid_is_lite(csid) ? 0x3C : 0x4C) \
						 + 0x10 * (rdi))

#define CSID_TOP_IRQ_STATUS	0x70
#define		TOP_IRQ_STATUS_RESET_DONE 0
#define CSID_TOP_IRQ_MASK	0x74
#define CSID_TOP_IRQ_CLEAR	0x78
#define CSID_TOP_IRQ_SET	0x7C
#define CSID_IRQ_CMD		0x80
#define		IRQ_CMD_CLEAR	0
#define		IRQ_CMD_SET	4

#define CSID_CSI2_RX_CFG0	0x100
#define		CSI2_RX_CFG0_NUM_ACTIVE_LANES	0
#define		CSI2_RX_CFG0_DL0_INPUT_SEL	4
#define		CSI2_RX_CFG0_DL1_INPUT_SEL	8
#define		CSI2_RX_CFG0_DL2_INPUT_SEL	12
#define		CSI2_RX_CFG0_DL3_INPUT_SEL	16
#define		CSI2_RX_CFG0_PHY_NUM_SEL	20
#define		CSI2_RX_CFG0_PHY_TYPE_SEL	24

#define CSID_CSI2_RX_CFG1	0x104
#define		CSI2_RX_CFG1_PACKET_ECC_CORRECTION_EN		0
#define		CSI2_RX_CFG1_DE_SCRAMBLE_EN			1
#define		CSI2_RX_CFG1_VC_MODE				2
#define		CSI2_RX_CFG1_COMPLETE_STREAM_EN			4
#define		CSI2_RX_CFG1_COMPLETE_STREAM_FRAME_TIMING	5
#define		CSI2_RX_CFG1_MISR_EN				6
#define		CSI2_RX_CFG1_CGC_MODE				7
#define			CGC_MODE_DYNAMIC_GATING		0
#define			CGC_MODE_ALWAYS_ON		1

#define CSID_IPP_CFG0			0x200
#define		IPP_CFG0_TIMESTAMP_EN	BIT(0)
#define		IPP_CFG0_FORMAT_MEASURE	BIT(1)
#define		IPP_CFG0_CROP_H_EN	BIT(5)
#define		IPP_CFG0_CROP_V_EN	BIT(6)
#define		IPP_CFG0_PIX_STORE_EN	BIT(7)
#define		IPP_CFG0_DECODE_FORMAT	12
#define		IPP_CFG0_DATA_TYPE	16
#define		IPP_CFG0_EARLY_EOF_EN	BIT(29)
#define		IPP_CFG0_ENABLE		BIT(31)
#define CSID_IPP_CFG1			0x204
#define CSID_IPP_CTRL			0x208
#define		IPP_CTRL_HALT_MODE	GENMASK(3, 2)
#define			IPP_HALT_MODE_MASTER	2
#define			IPP_HALT_MODE_SLAVE	3
#define		IPP_CTRL_MASTER_SEL	GENMASK(5, 4)
#define CSID_IPP_FRM_DROP_PATTERN	0x20c
#define CSID_IPP_FRM_DROP_PERIOD	0x210
#define CSID_IPP_IRQ_SUBSAMPLE_PATTERN	0x214
#define CSID_IPP_IRQ_SUBSAMPLE_PERIOD	0x218
#define CSID_IPP_HCROP			0x21c
#define CSID_IPP_VCROP			0x220
#define CSID_SOF_TIME_LO		0x90
#define CSID_SOF_TIME_HI		0x94
#define CSID_IPP_PIX_DROP_PATTERN	0x224
#define CSID_IPP_PIX_DROP_PERIOD	0x228
#define CSID_IPP_LINE_DROP_PATTERN	0x22c
#define CSID_IPP_LINE_DROP_PERIOD	0x230
#define CSID_IPP_STATUS			0x254
#define		IPP_STATUS_HALTED	BIT(0)

#define CSID_RDI_CFG0(rdi)			((csid_is_lite(csid) ? 0x200 : 0x300) \
						 + 0x100 * (rdi))
#define		RDI_CFG0_BYTE_CNTR_EN		0
#define		RDI_CFG0_FORMAT_MEASURE_EN	1
#define		RDI_CFG0_TIMESTAMP_EN		2
#define		RDI_CFG0_DROP_H_EN		3
#define		RDI_CFG0_DROP_V_EN		4
#define		RDI_CFG0_CROP_H_EN		5
#define		RDI_CFG0_CROP_V_EN		6
#define		RDI_CFG0_MISR_EN		7
#define		RDI_CFG0_CGC_MODE		8
#define			CGC_MODE_DYNAMIC	0
#define			CGC_MODE_ALWAYS_ON	1
#define		RDI_CFG0_PLAIN_ALIGNMENT	9
#define			PLAIN_ALIGNMENT_LSB	0
#define			PLAIN_ALIGNMENT_MSB	1
#define		RDI_CFG0_PLAIN_FORMAT		10
#define		RDI_CFG0_DECODE_FORMAT		12
#define		RDI_CFG0_DATA_TYPE		16
#define		RDI_CFG0_VIRTUAL_CHANNEL	22
#define		RDI_CFG0_DT_ID			27
#define		RDI_CFG0_EARLY_EOF_EN		29
#define		RDI_CFG0_PACKING_FORMAT		30
#define		RDI_CFG0_ENABLE			31

#define CSID_RDI_CFG1(rdi)			((csid_is_lite(csid) ? 0x204 : 0x304)\
						+ 0x100 * (rdi))
#define		RDI_CFG1_TIMESTAMP_STB_SEL	0
#define CSID_RDI_RPP_HCROP(rdi)			(CSID_RDI_CFG0(rdi) + 0x1c)
#define CSID_RDI_RPP_VCROP(rdi)			(CSID_RDI_CFG0(rdi) + 0x20)

#define CSID_RDI_CTRL(rdi)			((csid_is_lite(csid) ? 0x208 : 0x308)\
						+ 0x100 * (rdi))
#define		RDI_CTRL_HALT_CMD		0
#define			HALT_CMD_HALT_AT_FRAME_BOUNDARY		0
#define			HALT_CMD_RESUME_AT_FRAME_BOUNDARY	1
#define			HALT_CMD_HALT_IMMEDIATELY		2
#define		RDI_CTRL_HALT_MODE		2

#define CSID_RDI_FRM_DROP_PATTERN(rdi)			((csid_is_lite(csid) ? 0x20C : 0x30C)\
							+ 0x100 * (rdi))
#define CSID_RDI_FRM_DROP_PERIOD(rdi)			((csid_is_lite(csid) ? 0x210 : 0x310)\
							+ 0x100 * (rdi))
#define CSID_RDI_IRQ_SUBSAMPLE_PATTERN(rdi)		((csid_is_lite(csid) ? 0x214 : 0x314)\
							+ 0x100 * (rdi))
#define CSID_RDI_IRQ_SUBSAMPLE_PERIOD(rdi)		((csid_is_lite(csid) ? 0x218 : 0x318)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_PIX_DROP_PATTERN(rdi)		((csid_is_lite(csid) ? 0x224 : 0x324)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_PIX_DROP_PERIOD(rdi)		((csid_is_lite(csid) ? 0x228 : 0x328)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_LINE_DROP_PATTERN(rdi)		((csid_is_lite(csid) ? 0x22C : 0x32C)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_LINE_DROP_PERIOD(rdi)		((csid_is_lite(csid) ? 0x230 : 0x330)\
							+ 0x100 * (rdi))

#define CSID_TPG_CTRL		0x600
#define		TPG_CTRL_TEST_EN		0
#define		TPG_CTRL_FS_PKT_EN		1
#define		TPG_CTRL_FE_PKT_EN		2
#define		TPG_CTRL_NUM_ACTIVE_LANES	4
#define		TPG_CTRL_CYCLES_BETWEEN_PKTS	8
#define		TPG_CTRL_NUM_TRAIL_BYTES	20

#define CSID_TPG_VC_CFG0	0x604
#define		TPG_VC_CFG0_VC_NUM			0
#define		TPG_VC_CFG0_NUM_ACTIVE_SLOTS		8
#define			NUM_ACTIVE_SLOTS_0_ENABLED	0
#define			NUM_ACTIVE_SLOTS_0_1_ENABLED	1
#define			NUM_ACTIVE_SLOTS_0_1_2_ENABLED	2
#define			NUM_ACTIVE_SLOTS_0_1_3_ENABLED	3
#define		TPG_VC_CFG0_LINE_INTERLEAVING_MODE	10
#define			INTELEAVING_MODE_INTERLEAVED	0
#define			INTELEAVING_MODE_ONE_SHOT	1
#define		TPG_VC_CFG0_NUM_FRAMES			16

#define CSID_TPG_VC_CFG1	0x608
#define		TPG_VC_CFG1_H_BLANKING_COUNT		0
#define		TPG_VC_CFG1_V_BLANKING_COUNT		12
#define		TPG_VC_CFG1_V_BLANK_FRAME_WIDTH_SEL	24

#define CSID_TPG_LFSR_SEED	0x60C

#define CSID_TPG_DT_n_CFG_0(n)	(0x610 + (n) * 0xC)
#define		TPG_DT_n_CFG_0_FRAME_HEIGHT	0
#define		TPG_DT_n_CFG_0_FRAME_WIDTH	16

#define CSID_TPG_DT_n_CFG_1(n)	(0x614 + (n) * 0xC)
#define		TPG_DT_n_CFG_1_DATA_TYPE	0
#define		TPG_DT_n_CFG_1_ECC_XOR_MASK	8
#define		TPG_DT_n_CFG_1_CRC_XOR_MASK	16

#define CSID_TPG_DT_n_CFG_2(n)	(0x618 + (n) * 0xC)
#define		TPG_DT_n_CFG_2_PAYLOAD_MODE		0
#define		TPG_DT_n_CFG_2_USER_SPECIFIED_PAYLOAD	4
#define		TPG_DT_n_CFG_2_ENCODE_FORMAT		16

#define CSID_TPG_COLOR_BARS_CFG	0x640
#define		TPG_COLOR_BARS_CFG_UNICOLOR_BAR_EN	0
#define		TPG_COLOR_BARS_CFG_UNICOLOR_BAR_SEL	4
#define		TPG_COLOR_BARS_CFG_SPLIT_EN		5
#define		TPG_COLOR_BARS_CFG_ROTATE_PERIOD	8

#define CSID_TPG_COLOR_BOX_CFG	0x644
#define		TPG_COLOR_BOX_CFG_MODE		0
#define		TPG_COLOR_BOX_PATTERN_SEL	2

static void __csid_configure_rx(struct csid_device *csid,
				struct csid_phy_config *phy, int vc)
{
	u8 lane_cnt = csid->phy.lane_cnt;
	int val;

	if (!lane_cnt)
		lane_cnt = 4;

	val = (lane_cnt - 1) << CSI2_RX_CFG0_NUM_ACTIVE_LANES;
	val |= phy->lane_assign << CSI2_RX_CFG0_DL0_INPUT_SEL;
	val |= phy->csiphy_id << CSI2_RX_CFG0_PHY_NUM_SEL;
	val |= phy->is_cphy << CSI2_RX_CFG0_PHY_TYPE_SEL;
	writel_relaxed(val, csid->base + CSID_CSI2_RX_CFG0);

	val = 1 << CSI2_RX_CFG1_PACKET_ECC_CORRECTION_EN;
	if (vc > 3)
		val |= 1 << CSI2_RX_CFG1_VC_MODE;
	val |= 1 << CSI2_RX_CFG1_MISR_EN;
	writel_relaxed(val, csid->base + CSID_CSI2_RX_CFG1);
}

static void __csid_ctrl_rdi(struct csid_device *csid, int enable, u8 rdi)
{
	int val;

	if (enable)
		val = HALT_CMD_RESUME_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	else
		val = HALT_CMD_HALT_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	writel_relaxed(val, csid->base + CSID_RDI_CTRL(rdi));
}

static void __csid_configure_testgen(struct csid_device *csid, u8 enable, u8 port, u8 vc)
{
	struct csid_testgen_config *tg = &csid->testgen;
	struct v4l2_mbus_framefmt *input_format = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + port];
	const struct csid_format_info *format = csid_get_fmt_entry(csid->res->formats->formats,
								   csid->res->formats->nformats,
								   input_format->code);
	u8 lane_cnt = csid->phy.lane_cnt;
	u32 val;

	if (!lane_cnt)
		lane_cnt = 4;

	/* configure one DT, infinite frames */
	val = vc << TPG_VC_CFG0_VC_NUM;
	val |= INTELEAVING_MODE_ONE_SHOT << TPG_VC_CFG0_LINE_INTERLEAVING_MODE;
	val |= 0 << TPG_VC_CFG0_NUM_FRAMES;
	writel_relaxed(val, csid->base + CSID_TPG_VC_CFG0);

	val = 0x740 << TPG_VC_CFG1_H_BLANKING_COUNT;
	val |= 0x3ff << TPG_VC_CFG1_V_BLANKING_COUNT;
	writel_relaxed(val, csid->base + CSID_TPG_VC_CFG1);

	writel_relaxed(0x12345678, csid->base + CSID_TPG_LFSR_SEED);

	val = (input_format->height & 0x1fff) << TPG_DT_n_CFG_0_FRAME_HEIGHT;
	val |= (input_format->width & 0x1fff) << TPG_DT_n_CFG_0_FRAME_WIDTH;
	writel_relaxed(val, csid->base + CSID_TPG_DT_n_CFG_0(0));

	val = format->data_type << TPG_DT_n_CFG_1_DATA_TYPE;
	writel_relaxed(val, csid->base + CSID_TPG_DT_n_CFG_1(0));

	val = (tg->mode - 1) << TPG_DT_n_CFG_2_PAYLOAD_MODE;
	val |= 0xBE << TPG_DT_n_CFG_2_USER_SPECIFIED_PAYLOAD;
	val |= format->decode_format << TPG_DT_n_CFG_2_ENCODE_FORMAT;
	writel_relaxed(val, csid->base + CSID_TPG_DT_n_CFG_2(0));

	writel_relaxed(0, csid->base + CSID_TPG_COLOR_BARS_CFG);

	writel_relaxed(0, csid->base + CSID_TPG_COLOR_BOX_CFG);

	val = enable << TPG_CTRL_TEST_EN;
	val |= 1 << TPG_CTRL_FS_PKT_EN;
	val |= 1 << TPG_CTRL_FE_PKT_EN;
	val |= (lane_cnt - 1) << TPG_CTRL_NUM_ACTIVE_LANES;
	val |= 0x64 << TPG_CTRL_CYCLES_BETWEEN_PKTS;
	val |= 0xA << TPG_CTRL_NUM_TRAIL_BYTES;
	writel_relaxed(val, csid->base + CSID_TPG_CTRL);
}

static void __csid_configure_rdi_stream(struct csid_device *csid, u8 enable, u8 port, u8 vc)
{
	/* Source pads matching RDI channels on hardware. Pad 1 -> RDI0, Pad 2 -> RDI1, etc. */
	struct v4l2_mbus_framefmt *input_format = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + port];
	const struct csid_format_info *format = csid_get_fmt_entry(csid->res->formats->formats,
								   csid->res->formats->nformats,
								   input_format->code);
	u32 val;

	/*
	 * DT_ID is a two bit bitfield that is concatenated with
	 * the four least significant bits of the five bit VC
	 * bitfield to generate an internal CID value.
	 *
	 * CSID_RDI_CFG0(port)
	 * DT_ID : 28:27
	 * VC    : 26:22
	 * DT    : 21:16
	 *
	 * CID   : VC 3:0 << 2 | DT_ID 1:0
	 */
	u8 dt_id = port & 0x03;
	u8 dt = format->data_type;
	const struct csid_rdi_filter *filter = NULL;

	if (port < ARRAY_SIZE(csid->rdi_filter) && csid->rdi_filter[port].dt) {
		filter = &csid->rdi_filter[port];
		dt = filter->dt;
		vc = filter->vc;
		dt_id = filter->dt_id;
	}

	val = 1 << RDI_CFG0_BYTE_CNTR_EN;
	val |= 1 << RDI_CFG0_FORMAT_MEASURE_EN;
	val |= 1 << RDI_CFG0_TIMESTAMP_EN;
	if (filter && filter->unpack_width) {
		val |= DECODE_FORMAT_UNCOMPRESSED_10_BIT << RDI_CFG0_DECODE_FORMAT;
		val |= BIT(RDI_CFG0_PLAIN_FORMAT) | BIT(RDI_CFG0_CROP_H_EN) | BIT(RDI_CFG0_CROP_V_EN);
		writel_relaxed((u32)(filter->unpack_width - 1) << 16,
			       csid->base + CSID_RDI_RPP_HCROP(port));
		writel_relaxed((u32)(filter->unpack_height - 1) << 16,
			       csid->base + CSID_RDI_RPP_VCROP(port));
	} else {
		val |= DECODE_FORMAT_PAYLOAD_ONLY << RDI_CFG0_DECODE_FORMAT;
	}
	val |= dt << RDI_CFG0_DATA_TYPE;
	val |= vc << RDI_CFG0_VIRTUAL_CHANNEL;
	val |= dt_id << RDI_CFG0_DT_ID;
	writel_relaxed(val, csid->base + CSID_RDI_CFG0(port));

	/* CSID_TIMESTAMP_STB_POST_IRQ */
	val = 2 << RDI_CFG1_TIMESTAMP_STB_SEL;
	writel_relaxed(val, csid->base + CSID_RDI_CFG1(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_FRM_DROP_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_FRM_DROP_PATTERN(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_IRQ_SUBSAMPLE_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_IRQ_SUBSAMPLE_PATTERN(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_PIX_DROP_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_PIX_DROP_PATTERN(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_LINE_DROP_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_LINE_DROP_PATTERN(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_CTRL(port));

	val = readl_relaxed(csid->base + CSID_RDI_CFG0(port));
	val |= (u32)enable << RDI_CFG0_ENABLE;
	writel_relaxed(val, csid->base + CSID_RDI_CFG0(port));
}

static void csid_configure_ipp(struct csid_device *csid, bool enable)
{
	const struct csid_ipp_split *split = &csid->ipp_split;
	const struct v4l2_mbus_framefmt *src =
		&csid->fmt[MSM_CSID_PAD_FIRST_SRC + MSM_CSID_IPP];
	const struct csid_formats *formats = csid->res->formats;
	const struct csid_format_info *format;
	u32 cfg, status, ctrl = 0;

	if (split->sync == CSID_IPP_SYNC_MASTER)
		ctrl = FIELD_PREP(IPP_CTRL_HALT_MODE, IPP_HALT_MODE_MASTER);
	else if (split->sync == CSID_IPP_SYNC_SLAVE)
		ctrl = FIELD_PREP(IPP_CTRL_HALT_MODE, IPP_HALT_MODE_SLAVE) |
		       FIELD_PREP(IPP_CTRL_MASTER_SEL, split->master);

	if (!enable) {
		writel_relaxed(0, csid->base + CSID_IPP_IRQ_MASK);
		if (split->sync != CSID_IPP_SYNC_SLAVE)
			writel(ctrl | HALT_CMD_HALT_IMMEDIATELY, csid->base + CSID_IPP_CTRL);
		if (split->sync != CSID_IPP_SYNC_NONE &&
		    readl_poll_timeout(csid->base + CSID_IPP_STATUS, status,
				       status & IPP_STATUS_HALTED, 1000, 100000)) {
			dev_err_ratelimited(csid->camss->dev, "CSID%u IPP halt timed out\n",
					    csid->id);
			writel(HALT_CMD_HALT_IMMEDIATELY, csid->base + CSID_IPP_CTRL);
		}
		writel(0, csid->base + CSID_IPP_CFG0);
		return;
	}

	format = csid_get_fmt_entry(formats->formats, formats->nformats, src->code);
	cfg = format->data_type << IPP_CFG0_DATA_TYPE |
	      format->decode_format << IPP_CFG0_DECODE_FORMAT |
	      IPP_CFG0_PIX_STORE_EN | IPP_CFG0_FORMAT_MEASURE | IPP_CFG0_TIMESTAMP_EN;
	/* The last input line drives the IPP early EOF strobe on single IFEs too. */
	if (split->sync != CSID_IPP_SYNC_NONE || (csid->camx_paths & BIT(MSM_CSID_IPP))) {
		const struct v4l2_mbus_framefmt *sink = &csid->fmt[MSM_CSID_PAD_SINK];
		u32 hcrop = (sink->width - 1) << 16;

		if (split->sync != CSID_IPP_SYNC_NONE)
			hcrop = (u32)split->last_pixel << 16 | split->first_pixel;
		writel_relaxed(hcrop, csid->base + CSID_IPP_HCROP);
		writel_relaxed((sink->height - 1) << 16, csid->base + CSID_IPP_VCROP);
		cfg |= IPP_CFG0_CROP_H_EN | IPP_CFG0_CROP_V_EN | IPP_CFG0_EARLY_EOF_EN;
	}

	writel_relaxed(cfg, csid->base + CSID_IPP_CFG0);
	/* Use the timestamp strobe after IRQ subsampling. */
	writel_relaxed(2, csid->base + CSID_IPP_CFG1);
	writel_relaxed(0, csid->base + CSID_IPP_FRM_DROP_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_FRM_DROP_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_IRQ_SUBSAMPLE_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_PIX_DROP_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_PIX_DROP_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_LINE_DROP_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_LINE_DROP_PERIOD);
	writel_relaxed(IPP_IRQ_FIFO_OVERFLOW, csid->base + CSID_IPP_IRQ_MASK);
	writel(cfg | IPP_CFG0_ENABLE, csid->base + CSID_IPP_CFG0);
	/* The slave starts on the master's frame-boundary command. */
	if (split->sync != CSID_IPP_SYNC_SLAVE)
		ctrl |= HALT_CMD_RESUME_AT_FRAME_BOUNDARY;
	writel(ctrl, csid->base + CSID_IPP_CTRL);
}

static void csid_configure_stream(struct csid_device *csid, u8 enable)
{
	struct csid_testgen_config *tg = &csid->testgen;
	u8 i;

	/* Loop through all enabled ports and configure a stream for each */
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			if (tg->enabled)
				__csid_configure_testgen(csid, enable, i, 0);

			if (csid->res->has_ipp && i == MSM_CSID_IPP) {
				__csid_configure_rx(csid, &csid->phy, 0);
				csid_configure_ipp(csid, enable);
				continue;
			}
			if (!enable && (csid->res->has_ipp || csid->camx_paths)) {
				writel_relaxed(HALT_CMD_HALT_IMMEDIATELY,
					       csid->base + CSID_RDI_CTRL(i));
				writel(0, csid->base + CSID_RDI_CFG0(i));
				continue;
			}

			__csid_configure_rdi_stream(csid, enable, i, 0);
			__csid_configure_rx(csid, &csid->phy, 0);
			__csid_ctrl_rdi(csid, enable, i);
		}
}

static int csid_configure_testgen_pattern(struct csid_device *csid, s32 val)
{
	if (val > 0 && val <= csid->testgen.nmodes)
		csid->testgen.mode = val;

	return 0;
}

/*
 * csid_isr - CSID module interrupt service routine
 * @irq: Interrupt line
 * @dev: CSID device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t csid_isr(int irq, void *dev)
{
	struct csid_device *csid = dev;
	int num_rdi = csid->res->has_ipp ? MSM_CSID_IPP : MSM_CSID_MAX_SRC_STREAMS;
	u32 val;
	u8 reset_done;
	int i;

	val = readl_relaxed(csid->base + CSID_TOP_IRQ_STATUS);
	writel_relaxed(val, csid->base + CSID_TOP_IRQ_CLEAR);
	reset_done = val & BIT(TOP_IRQ_STATUS_RESET_DONE);

	val = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_STATUS);
	writel_relaxed(val, csid->base + CSID_CSI2_RX_IRQ_CLEAR);

	if (csid->res->has_ipp) {
		val = readl_relaxed(csid->base + CSID_IPP_IRQ_STATUS);
		writel_relaxed(val, csid->base + CSID_IPP_IRQ_CLEAR);
		if (val & IPP_IRQ_FIFO_OVERFLOW)
			dev_err_ratelimited(csid->camss->dev, "CSID%u IPP FIFO overflow\n",
					    csid->id);
	}

	/* Read and clear IRQ status for each enabled RDI channel */
	for (i = 0; i < num_rdi; i++)
		if (csid->phy.en_vc & BIT(i)) {
			val = readl_relaxed(csid->base + CSID_CSI2_RDIN_IRQ_STATUS(i));
			writel_relaxed(val, csid->base + CSID_CSI2_RDIN_IRQ_CLEAR(i));
		}

	val = 1 << IRQ_CMD_CLEAR;
	writel_relaxed(val, csid->base + CSID_IRQ_CMD);

	if (reset_done)
		complete(&csid->reset_complete);

	return IRQ_HANDLED;
}

/*
 * csid_reset - Trigger reset on CSID module and wait to complete
 * @csid: CSID device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int csid_reset(struct csid_device *csid)
{
	unsigned long time;
	u32 val;

	reinit_completion(&csid->reset_complete);

	writel_relaxed(1, csid->base + CSID_TOP_IRQ_CLEAR);
	writel_relaxed(1, csid->base + CSID_IRQ_CMD);
	writel_relaxed(1, csid->base + CSID_TOP_IRQ_MASK);
	writel_relaxed(1, csid->base + CSID_IRQ_CMD);

	/* preserve registers */
	val = 0x1e << RST_STROBES;
	writel_relaxed(val, csid->base + CSID_RST_STROBES);

	time = wait_for_completion_timeout(&csid->reset_complete,
					   msecs_to_jiffies(CSID_RESET_TIMEOUT_MS));
	if (!time) {
		dev_err(csid->camss->dev, "CSID reset timeout\n");
		return -EIO;
	}

	return 0;
}

static void csid_subdev_init(struct csid_device *csid)
{
	csid->testgen.modes = csid_testgen_modes;
	csid->testgen.nmodes = CSID_PAYLOAD_MODE_NUM_SUPPORTED_GEN2;
}

u64 camss_csid_gen2_sof_ns(const struct csid_device *csid, u8 port)
{
	void __iomem *base = csid->base +
		(csid->res->has_ipp && port == MSM_CSID_IPP ? CSID_IPP_CFG0 : CSID_RDI_CFG0(port));
	u32 high = readl_relaxed(base + CSID_SOF_TIME_HI);
	u32 low = readl_relaxed(base + CSID_SOF_TIME_LO);
	u64 ticks;

	if (high != readl_relaxed(base + CSID_SOF_TIME_HI))
		return 0;
	ticks = (u64)high << 32 | low;

	/* The CSID latches the 19.2 MHz QTimer at the start of frame. */
	return mul_u64_u32_div(ticks, 10000, 192);
}

const struct csid_hw_ops csid_ops_gen2 = {
	.configure_stream = csid_configure_stream,
	.configure_testgen_pattern = csid_configure_testgen_pattern,
	.hw_version = csid_hw_version,
	.isr = csid_isr,
	.reset = csid_reset,
	.src_pad_code = csid_src_pad_code,
	.subdev_init = csid_subdev_init,
};
