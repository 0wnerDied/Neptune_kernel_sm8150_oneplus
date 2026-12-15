/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QC_MSM_CAMSS_VFE_17X_H
#define QC_MSM_CAMSS_VFE_17X_H

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/types.h>

#define VFE_CGC_OVERRIDE_LENS			0x02c
#define VFE_CGC_OVERRIDE_STATS			0x030
#define VFE_CGC_OVERRIDE_COLOR			0x034
#define VFE_CGC_OVERRIDE_ZOOM			0x038
#define VFE_CGC_OVERRIDE_BUS			0x03c
#define VFE_MODULE_STATS_EN			0x044
#define VFE_MODULE_ZOOM_EN			0x04c
#define VFE_ZOOM_PIXEL_RAW_DUMP_EN		BIT(17)

#define VFE_CAMIF_CMD				0x478
#define VFE_CAMIF_CLEAR_STATUS			BIT(2)
#define VFE_CAMIF_CFG				0x47c
#define VFE_CAMIF_CFG_BUS_SUBSAMPLE_EN		BIT(5)
#define VFE_CAMIF_CFG_VFE_OUTPUT_EN		BIT(6)
#define VFE_CAMIF_CFG_BUS_OUTPUT_EN		BIT(7)
#define VFE_CAMIF_CFG_RAW_CROP_EN		BIT(22)
#define VFE_CAMIF_LINE_SKIP			0x488
#define VFE_CAMIF_PIXEL_SKIP			0x48c
#define VFE_CAMIF_SKIP_PERIOD			0x490
#define VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN		0x49c
#define VFE_CAMIF_RAW_CROP_WIDTH			0xce4
#define VFE_CAMIF_RAW_CROP_HEIGHT		0xce8

#define VFE_DSP_TO_SEL				0xf00
#define VFE_RAW_DUMP_CFG				0xf04
#define VFE_RAW_DUMP_CAMIF			0
#define VFE_ISP_FLUSH_HALT_CFG			0xf80
#define VFE_ISP_FLUSH_HALT_ENABLE		BIT(0)
#define VFE_ISP_FLUSH_HALT_PATTERN		GENMASK(31, 16)
#define VFE_ISP_FLUSH_HALT_ALTERNATE		0xaaaa
#define VFE_ISP_FLUSH_HALT_CAMIF			(VFE_ISP_FLUSH_HALT_ENABLE | \
						 FIELD_PREP_CONST(VFE_ISP_FLUSH_HALT_PATTERN, \
								  VFE_ISP_FLUSH_HALT_ALTERNATE))

struct vfe_line;
struct vfe_device;

void vfe_175_raw_flush_halt(struct vfe_line *line, bool enable);
void vfe_175_sof_irq(struct vfe_line *line, bool enable);
void vfe_175_reg_update_paths(struct vfe_device *vfe, unsigned long paths);
int vfe_175_quiesce_rdi(struct vfe_device *vfe, unsigned long paths);

#endif
