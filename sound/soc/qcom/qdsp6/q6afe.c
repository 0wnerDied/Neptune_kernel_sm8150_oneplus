// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/completion.h>
#include <linux/dma-buf.h>
#include <linux/slab.h>
#include <linux/kernel.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/module.h>
#include <linux/kref.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/guacamole.h>
#include <linux/rcupdate.h>
#include <linux/spinlock.h>
#include <linux/delay.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/apr.h>
#include <linux/unaligned.h>
#include <sound/soc.h>
#include <sound/soc-dai.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include "q6dsp-errno.h"
#include "q6core.h"
#include "q6afe.h"
#include "q6afe-a2dp.h"
#include "q6afe-proxy.h"
#include "q6dsp-dma.h"
#include "q6elliptic.h"

/* AFE CMDs */
#define AFE_PSEUDOPORT_CMD_START		0x000100cf
#define AFE_PSEUDOPORT_CMD_STOP		0x000100d0
#define AFE_PSEUDOPORT_RX_1		0x8001
#define AFE_PSEUDOPORT_TX_1		0x8002
#define AFE_PORT_ID_VOICE2_PLAYBACK_TX	0x8002
#define AFE_PORT_ID_VOICE_RECORD_RX	0x8003
#define AFE_PORT_ID_VOICE_RECORD_TX	0x8004
#define AFE_PORT_ID_VOICE_PLAYBACK_TX	0x8005
#define AFE_PARAM_ID_PSEUDO_PORT_CONFIG	0x00010219
#define AFE_PORT_CMD_DEVICE_START	0x000100E5
#define AFE_PORT_CMD_DEVICE_STOP	0x000100E6
#define AFE_PORT_CMD_SET_PARAM_V2	0x000100EF
#define AFE_PORT_CMD_SET_PARAM_V3	0x000100FA
#define AFE_SVC_CMD_SET_PARAM		0x000100f3
#define AFE_SVC_CMD_SET_PARAM_V2		0x000100fc
#define AFE_MODULE_HW_MAD		0x00010230
#define AFE_PARAM_ID_HW_MAD_CTRL		0x00010232
#define AFE_PARAM_ID_SLIMBUS_SLAVE_PORT_CFG	0x00010233
#define AFE_MODULE_CDC_DEV_CFG		0x00010234
#define AFE_PARAM_ID_CDC_REG_CFG		0x00010236
#define AFE_PARAM_ID_CDC_REG_CFG_INIT	0x00010237
#define AFE_PARAM_ID_CDC_REG_PAGE_CFG	0x00010296
#define AFE_PORT_CMDRSP_GET_PARAM_V2	0x00010106
#define AFE_PARAM_ID_HDMI_CONFIG	0x00010210
#define AFE_MODULE_AUDIO_DEV_INTERFACE	0x0001020C
#define AFE_MODULE_TDM			0x0001028A
#define AFE_TOPOLOGY_DEFAULT_TX		0x000112fb
#define AFE_TOPOLOGY_DEFAULT_RX		0x000112fc
#define AFE_MODULE_PORT			0x000102a6
#define AFE_PARAM_ID_PORT_MEDIA_TYPE	0x000102a7
#define AFE_SB_FORMAT_COMPRESSED	3

#define AFE_MODULE_ID_ENCODER		0x00013229
#define AFE_MODULE_ID_PACKETIZER_COP	0x0001322a
#define AFE_ENCODER_PARAM_FORMAT	0x0001322b
#define AFE_ENCODER_PARAM_CONFIG	0x0001322c
#define AFE_ENCODER_PARAM_PACKETIZER	0x0001322e
#define AFE_MODULE_ID_DECODER		0x00013231
#define AFE_MODULE_ID_DEPACKETIZER_COP	0x00013233
#define AFE_DECODER_PARAM_DEPACKETIZER	0x00013235
#define AFE_ENCODER_PARAM_SCRAMBLING	0x0001323c
#define AFE_ENCDEC_PARAM_IMC		0x0001323d
#define AFE_ENCODER_PARAM_BITRATE_MAP	0x000132e1
#define AFE_MODULE_ID_DEPACKETIZER_V1	0x000132e9
#define AFE_ENCODER_PARAM_AAC_FRAME_SIZE	0x000132ea
#define AFE_ENCODER_PARAM_APTX_SYNC	0x00013205
#define AFE_ENCODER_PARAM_APTX_INIT	0x00013324
#define AFE_ENCODER_PARAM_APTX_MONO	0x0001332a

#define AFE_PARAM_ID_CDC_SLIMBUS_SLAVE_CFG 0x00010235
#define AFE_PARAM_ID_USB_AUDIO_DEV_PARAMS    0x000102A5
#define AFE_PARAM_ID_USB_AUDIO_DEV_LPCM_FMT 0x000102AA

#define AFE_PARAM_ID_LPAIF_CLK_CONFIG	0x00010238
#define AFE_PARAM_ID_INT_DIGITAL_CDC_CLK_CONFIG	0x00010239

#define AFE_PARAM_ID_SLIMBUS_CONFIG    0x00010212
#define AFE_PARAM_ID_I2S_CONFIG	0x0001020D
#define AFE_PARAM_ID_SET_TOPOLOGY	0x0001025A
#define AFE_PARAM_ID_DEVICE_HW_DELAY	0x00010243
#define AFE_PARAM_ID_TDM_CONFIG	0x0001029D
#define AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG	0x00010297
#define AFE_PARAM_ID_CODEC_DMA_CONFIG	0x000102B8
#define AFE_PARAM_ID_USB_AUDIO_CONFIG    0x000102A4
#define AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST	0x000100f4
#define AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST   0x000100f5
#define AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST	0x000100f6

/* I2S config specific */
#define AFE_API_VERSION_I2S_CONFIG	0x1
#define AFE_PORT_I2S_SD0		0x1
#define AFE_PORT_I2S_SD1		0x2
#define AFE_PORT_I2S_SD2		0x3
#define AFE_PORT_I2S_SD3		0x4
#define AFE_PORT_I2S_SD0_MASK		BIT(0x0)
#define AFE_PORT_I2S_SD1_MASK		BIT(0x1)
#define AFE_PORT_I2S_SD2_MASK		BIT(0x2)
#define AFE_PORT_I2S_SD3_MASK		BIT(0x3)
#define AFE_PORT_I2S_SD0_1_MASK		GENMASK(1, 0)
#define AFE_PORT_I2S_SD2_3_MASK		GENMASK(3, 2)
#define AFE_PORT_I2S_SD0_1_2_MASK	GENMASK(2, 0)
#define AFE_PORT_I2S_SD0_1_2_3_MASK	GENMASK(3, 0)
#define AFE_PORT_I2S_QUAD01		0x5
#define AFE_PORT_I2S_QUAD23		0x6
#define AFE_PORT_I2S_6CHS		0x7
#define AFE_PORT_I2S_8CHS		0x8
#define AFE_PORT_I2S_MONO		0x0
#define AFE_PORT_I2S_STEREO		0x1
#define AFE_PORT_CONFIG_I2S_WS_SRC_EXTERNAL	0x0
#define AFE_PORT_CONFIG_I2S_WS_SRC_INTERNAL	0x1
#define AFE_LINEAR_PCM_DATA				0x0

#define AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG 0x1

/* Port IDs */
#define AFE_API_VERSION_HDMI_CONFIG	0x1
#define AFE_PORT_ID_MULTICHAN_HDMI_RX	0x100E
#define AFE_PORT_ID_HDMI_OVER_DP_RX	0x6020

/* USB AFE port */
#define AFE_PORT_ID_USB_RX                       0x7000
#define AFE_PORT_ID_USB_TX                       0x7001

#define AFE_API_VERSION_SLIMBUS_CONFIG 0x1
/* Clock set API version */
#define AFE_API_VERSION_CLOCK_SET 1
#define Q6AFE_LPASS_CLK_CONFIG_API_VERSION	0x1
#define AFE_MODULE_CLOCK_SET		0x0001028F
#define AFE_PARAM_ID_CLOCK_SET		0x00010290

/* SLIMbus Rx port on channel 0. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_0_RX      0x4000
/* SLIMbus Tx port on channel 0. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_0_TX      0x4001
/* SLIMbus Rx port on channel 1. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_1_RX      0x4002
/* SLIMbus Tx port on channel 1. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_1_TX      0x4003
/* SLIMbus Rx port on channel 2. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_RX      0x4004
/* SLIMbus Tx port on channel 2. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_TX      0x4005
/* SLIMbus Rx port on channel 3. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_3_RX      0x4006
/* SLIMbus Tx port on channel 3. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_3_TX      0x4007
/* SLIMbus Rx port on channel 4. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_4_RX      0x4008
/* SLIMbus Tx port on channel 4. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_4_TX      0x4009
/* SLIMbus Rx port on channel 5. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_RX      0x400a
/* SLIMbus Tx port on channel 5. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_TX      0x400b
/* SLIMbus Rx port on channel 6. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_6_RX      0x400c
/* SLIMbus Tx port on channel 6. */
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_6_TX      0x400d
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_RX      0x400e
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_TX      0x400f
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_8_RX      0x4010
#define AFE_PORT_ID_SLIMBUS_MULTI_CHAN_8_TX      0x4011
#define AFE_MODULE_LOOPBACK                      0x00010205
#define AFE_PARAM_ID_LOOPBACK_CONFIG             0x0001020b
#define AFE_API_VERSION_LOOPBACK_CONFIG          1
#define AFE_LB_MODE_DEFAULT                      1

#define AFE_SLIMBUS_DEVICE_1			0
#define AFE_SLIMBUS_DEVICE_2			1
#define AFE_PORT_ID_PRIMARY_MI2S_RX         0x1000
#define AFE_PORT_ID_PRIMARY_MI2S_TX         0x1001
#define AFE_PORT_ID_SECONDARY_MI2S_RX       0x1002
#define AFE_PORT_ID_SECONDARY_MI2S_TX       0x1003
#define AFE_PORT_ID_TERTIARY_MI2S_RX        0x1004
#define AFE_PORT_ID_TERTIARY_MI2S_TX        0x1005
#define AFE_PORT_ID_QUATERNARY_MI2S_RX      0x1006
#define AFE_PORT_ID_QUATERNARY_MI2S_TX      0x1007
#define AFE_PORT_ID_QUINARY_MI2S_RX	    0x1016
#define AFE_PORT_ID_QUINARY_MI2S_TX	    0x1017
#define AFE_PORT_ID_SENARY_MI2S_RX          0x1018
#define AFE_PORT_ID_SENARY_MI2S_TX          0x1019
#define AFE_PORT_ID_INT0_MI2S_RX	    0x102e
#define AFE_PORT_ID_INT0_MI2S_TX	    0x102f
#define AFE_PORT_ID_INT1_MI2S_RX	    0x1030
#define AFE_PORT_ID_INT1_MI2S_TX	    0x1031
#define AFE_PORT_ID_INT2_MI2S_RX	    0x1032
#define AFE_PORT_ID_INT2_MI2S_TX	    0x1033
#define AFE_PORT_ID_INT3_MI2S_RX	    0x1034
#define AFE_PORT_ID_INT3_MI2S_TX	    0x1035
#define AFE_PORT_ID_INT4_MI2S_RX	    0x1036
#define AFE_PORT_ID_INT4_MI2S_TX	    0x1037
#define AFE_PORT_ID_INT5_MI2S_RX	    0x1038
#define AFE_PORT_ID_INT5_MI2S_TX	    0x1039
#define AFE_PORT_ID_INT6_MI2S_RX	    0x103a
#define AFE_PORT_ID_INT6_MI2S_TX	    0x103b

/* Start of the range of port IDs for TDM devices. */
#define AFE_PORT_ID_TDM_PORT_RANGE_START	0x9000

/* End of the range of port IDs for TDM devices. */
#define AFE_PORT_ID_TDM_PORT_RANGE_END \
	(AFE_PORT_ID_TDM_PORT_RANGE_START+0x50-1)

/* Size of the range of port IDs for TDM ports. */
#define AFE_PORT_ID_TDM_PORT_RANGE_SIZE \
	(AFE_PORT_ID_TDM_PORT_RANGE_END - \
	AFE_PORT_ID_TDM_PORT_RANGE_START+1)

#define AFE_PORT_ID_PRIMARY_TDM_RX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x00)
#define AFE_PORT_ID_PRIMARY_TDM_RX_1 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x02)
#define AFE_PORT_ID_PRIMARY_TDM_RX_2 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x04)
#define AFE_PORT_ID_PRIMARY_TDM_RX_3 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x06)
#define AFE_PORT_ID_PRIMARY_TDM_RX_4 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x08)
#define AFE_PORT_ID_PRIMARY_TDM_RX_5 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x0A)
#define AFE_PORT_ID_PRIMARY_TDM_RX_6 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x0C)
#define AFE_PORT_ID_PRIMARY_TDM_RX_7 \
	(AFE_PORT_ID_PRIMARY_TDM_RX + 0x0E)

#define AFE_PORT_ID_PRIMARY_TDM_TX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x01)
#define AFE_PORT_ID_PRIMARY_TDM_TX_1 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x02)
#define AFE_PORT_ID_PRIMARY_TDM_TX_2 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x04)
#define AFE_PORT_ID_PRIMARY_TDM_TX_3 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x06)
#define AFE_PORT_ID_PRIMARY_TDM_TX_4 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x08)
#define AFE_PORT_ID_PRIMARY_TDM_TX_5 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x0A)
#define AFE_PORT_ID_PRIMARY_TDM_TX_6 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x0C)
#define AFE_PORT_ID_PRIMARY_TDM_TX_7 \
	(AFE_PORT_ID_PRIMARY_TDM_TX + 0x0E)

#define AFE_PORT_ID_SECONDARY_TDM_RX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x10)
#define AFE_PORT_ID_SECONDARY_TDM_RX_1 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x02)
#define AFE_PORT_ID_SECONDARY_TDM_RX_2 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x04)
#define AFE_PORT_ID_SECONDARY_TDM_RX_3 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x06)
#define AFE_PORT_ID_SECONDARY_TDM_RX_4 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x08)
#define AFE_PORT_ID_SECONDARY_TDM_RX_5 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x0A)
#define AFE_PORT_ID_SECONDARY_TDM_RX_6 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x0C)
#define AFE_PORT_ID_SECONDARY_TDM_RX_7 \
	(AFE_PORT_ID_SECONDARY_TDM_RX + 0x0E)

#define AFE_PORT_ID_SECONDARY_TDM_TX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x11)
#define AFE_PORT_ID_SECONDARY_TDM_TX_1 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x02)
#define AFE_PORT_ID_SECONDARY_TDM_TX_2 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x04)
#define AFE_PORT_ID_SECONDARY_TDM_TX_3 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x06)
#define AFE_PORT_ID_SECONDARY_TDM_TX_4 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x08)
#define AFE_PORT_ID_SECONDARY_TDM_TX_5 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x0A)
#define AFE_PORT_ID_SECONDARY_TDM_TX_6 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x0C)
#define AFE_PORT_ID_SECONDARY_TDM_TX_7 \
	(AFE_PORT_ID_SECONDARY_TDM_TX + 0x0E)

#define AFE_PORT_ID_TERTIARY_TDM_RX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x20)
#define AFE_PORT_ID_TERTIARY_TDM_RX_1 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x02)
#define AFE_PORT_ID_TERTIARY_TDM_RX_2 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x04)
#define AFE_PORT_ID_TERTIARY_TDM_RX_3 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x06)
#define AFE_PORT_ID_TERTIARY_TDM_RX_4 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x08)
#define AFE_PORT_ID_TERTIARY_TDM_RX_5 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x0A)
#define AFE_PORT_ID_TERTIARY_TDM_RX_6 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x0C)
#define AFE_PORT_ID_TERTIARY_TDM_RX_7 \
	(AFE_PORT_ID_TERTIARY_TDM_RX + 0x0E)

#define AFE_PORT_ID_TERTIARY_TDM_TX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x21)
#define AFE_PORT_ID_TERTIARY_TDM_TX_1 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x02)
#define AFE_PORT_ID_TERTIARY_TDM_TX_2 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x04)
#define AFE_PORT_ID_TERTIARY_TDM_TX_3 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x06)
#define AFE_PORT_ID_TERTIARY_TDM_TX_4 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x08)
#define AFE_PORT_ID_TERTIARY_TDM_TX_5 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x0A)
#define AFE_PORT_ID_TERTIARY_TDM_TX_6 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x0C)
#define AFE_PORT_ID_TERTIARY_TDM_TX_7 \
	(AFE_PORT_ID_TERTIARY_TDM_TX + 0x0E)

#define AFE_PORT_ID_QUATERNARY_TDM_RX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x30)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_1 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x02)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_2 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x04)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_3 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x06)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_4 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x08)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_5 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x0A)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_6 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x0C)
#define AFE_PORT_ID_QUATERNARY_TDM_RX_7 \
	(AFE_PORT_ID_QUATERNARY_TDM_RX + 0x0E)

#define AFE_PORT_ID_QUATERNARY_TDM_TX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x31)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_1 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x02)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_2 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x04)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_3 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x06)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_4 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x08)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_5 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x0A)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_6 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x0C)
#define AFE_PORT_ID_QUATERNARY_TDM_TX_7 \
	(AFE_PORT_ID_QUATERNARY_TDM_TX + 0x0E)

#define AFE_PORT_ID_QUINARY_TDM_RX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x40)
#define AFE_PORT_ID_QUINARY_TDM_RX_1 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x02)
#define AFE_PORT_ID_QUINARY_TDM_RX_2 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x04)
#define AFE_PORT_ID_QUINARY_TDM_RX_3 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x06)
#define AFE_PORT_ID_QUINARY_TDM_RX_4 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x08)
#define AFE_PORT_ID_QUINARY_TDM_RX_5 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x0A)
#define AFE_PORT_ID_QUINARY_TDM_RX_6 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x0C)
#define AFE_PORT_ID_QUINARY_TDM_RX_7 \
	(AFE_PORT_ID_QUINARY_TDM_RX + 0x0E)

#define AFE_PORT_ID_QUINARY_TDM_TX \
	(AFE_PORT_ID_TDM_PORT_RANGE_START + 0x41)
#define AFE_PORT_ID_QUINARY_TDM_TX_1 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x02)
#define AFE_PORT_ID_QUINARY_TDM_TX_2 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x04)
#define AFE_PORT_ID_QUINARY_TDM_TX_3 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x06)
#define AFE_PORT_ID_QUINARY_TDM_TX_4 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x08)
#define AFE_PORT_ID_QUINARY_TDM_TX_5 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x0A)
#define AFE_PORT_ID_QUINARY_TDM_TX_6 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x0C)
#define AFE_PORT_ID_QUINARY_TDM_TX_7 \
	(AFE_PORT_ID_QUINARY_TDM_TX + 0x0E)

/* AFE WSA Codec DMA Rx port 0 */
#define AFE_PORT_ID_WSA_CODEC_DMA_RX_0	0xB000
/* AFE WSA Codec DMA Tx port 0 */
#define AFE_PORT_ID_WSA_CODEC_DMA_TX_0	0xB001
/* AFE WSA Codec DMA Rx port 1 */
#define AFE_PORT_ID_WSA_CODEC_DMA_RX_1	0xB002
/* AFE WSA Codec DMA Tx port 1 */
#define AFE_PORT_ID_WSA_CODEC_DMA_TX_1	0xB003
/* AFE WSA Codec DMA Tx port 2 */
#define AFE_PORT_ID_WSA_CODEC_DMA_TX_2	0xB005
/* AFE VA Codec DMA Tx port 0 */
#define AFE_PORT_ID_VA_CODEC_DMA_TX_0	0xB021
/* AFE VA Codec DMA Tx port 1 */
#define AFE_PORT_ID_VA_CODEC_DMA_TX_1	0xB023
/* AFE VA Codec DMA Tx port 2 */
#define AFE_PORT_ID_VA_CODEC_DMA_TX_2	0xB025
/* AFE Rx Codec DMA Rx port 0 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_0	0xB030
/* AFE Tx Codec DMA Tx port 0 */
#define AFE_PORT_ID_TX_CODEC_DMA_TX_0	0xB031
/* AFE Rx Codec DMA Rx port 1 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_1	0xB032
/* AFE Tx Codec DMA Tx port 1 */
#define AFE_PORT_ID_TX_CODEC_DMA_TX_1	0xB033
/* AFE Rx Codec DMA Rx port 2 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_2	0xB034
/* AFE Tx Codec DMA Tx port 2 */
#define AFE_PORT_ID_TX_CODEC_DMA_TX_2	0xB035
/* AFE Rx Codec DMA Rx port 3 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_3	0xB036
/* AFE Tx Codec DMA Tx port 3 */
#define AFE_PORT_ID_TX_CODEC_DMA_TX_3	0xB037
/* AFE Rx Codec DMA Rx port 4 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_4	0xB038
/* AFE Tx Codec DMA Tx port 4 */
#define AFE_PORT_ID_TX_CODEC_DMA_TX_4	0xB039
/* AFE Rx Codec DMA Rx port 5 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_5	0xB03A
/* AFE Tx Codec DMA Tx port 5 */
#define AFE_PORT_ID_TX_CODEC_DMA_TX_5	0xB03B
/* AFE Rx Codec DMA Rx port 6 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_6	0xB03C
/* AFE Rx Codec DMA Rx port 7 */
#define AFE_PORT_ID_RX_CODEC_DMA_RX_7	0xB03E

#define Q6AFE_LPASS_MODE_CLK1_VALID 1
#define Q6AFE_LPASS_MODE_CLK2_VALID 2
#define Q6AFE_LPASS_CLK_SRC_INTERNAL 1
#define Q6AFE_LPASS_CLK_ROOT_DEFAULT 0
#define AFE_API_VERSION_TDM_CONFIG              1
#define AFE_API_VERSION_SLOT_MAPPING_CONFIG	1
#define AFE_API_VERSION_CODEC_DMA_CONFIG	1

#define TIMEOUT_MS 3000
#define AFE_CMD_RESP_AVAIL	0
#define AFE_CMD_RESP_NONE	1
#define AFE_CLK_TOKEN		1024
#define AFE_CAL_TOKEN		BIT(31)
#define AFE_CMD_MAP		0x000100ea
#define AFE_RSP_MAP		0x000100eb
#define AFE_CMD_UNMAP		0x000100ec
#define AFE_SHMEM8_4K_POOL	3
#define AFE_PROXY_TOKEN		BIT(30)
#define AFE_PROXY_REGISTER	0x000100e0
#define AFE_PROXY_UNREGISTER	0x000100e1
#define AFE_PROXY_WRITE		0x000100ed
#define AFE_PROXY_READ		0x000100ee
#define AFE_PROXY_STATUS	0x00010105
#define AFE_PROXY_STATUS_STOP	1
#define AFE_PARAM_ID_RT_PROXY_CONFIG	0x00010213
#define AFE_PORT_ID_RT_PROXY_RX	0x2000
#define AFE_PORT_ID_RT_PROXY_TX	0x2001
#define AFE_MODULE_FEEDBACK	0x00010257
#define AFE_PARAM_ID_FEEDBACK_PATH_CFG	0x0001022c
#define AFE_MODULE_NXP_SPEAKER_RX	0x1000b911
#define AFE_PARAM_NXP_SPEAKER_COMMAND	0x1000b921

struct q6afe_calibration_slot {
	struct list_head node;
	struct dma_buf *dmabuf;
	struct q6dsp_dma_lease *lease;
	enum q6afe_calibration_type type;
	phys_addr_t address;
	u32 slot;
	u32 handle;
	u32 capacity;
	u32 acdb_id;
	u32 rate;
	u32 size;
	bool instance_id_supported;
};

struct q6afe_calibration_topology {
	struct list_head node;
	u32 slot;
	u32 acdb_id;
	u32 topology;
	bool capture;
	bool listen;
};

struct q6afe_calibration_hw_delay {
	struct list_head node;
	u32 slot;
	u32 acdb_id;
	bool capture;
	size_t count;
	struct q6afe_hw_delay_entry *entries;
};

struct q6afe_calibration_reply {
	struct completion done;
	u32 token;
	u32 opcode;
	u32 handle;
	int status;
};

struct q6afe_map_packet {
	struct apr_hdr hdr;
	__le16 pool;
	__le16 regions;
	__le32 property;
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 size;
} __packed;

struct q6afe_unmap_packet {
	struct apr_hdr hdr;
	__le32 handle;
} __packed;

struct q6afe_proxy_config {
	__le32 version;
	__le16 bit_width;
	__le16 interleaved;
	__le16 frame_size;
	__le16 jitter_allowance;
	__le16 low_water_mark;
	__le16 high_water_mark;
	__le32 sample_rate;
	__le16 num_channels;
	__le16 reserved;
};

struct q6afe_proxy_subscription {
	struct apr_hdr hdr;
	__le16 port;
	__le16 reserved;
} __packed;

struct q6afe_proxy_packet {
	struct apr_hdr hdr;
	__le16 port;
	__le16 reserved;
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 handle;
	__le32 bytes;
} __packed;

static_assert(sizeof(struct q6afe_proxy_config) == 24);
static_assert(sizeof(struct q6afe_proxy_packet) == APR_HDR_SIZE + 20);

struct q6afe_calibration_packet {
	struct apr_hdr hdr;
	__le16 port;
	__le16 size_v2;
	__le32 addr_lo;
	__le32 addr_hi;
	__le32 handle;
	__le32 size_v3;
} __packed;

struct q6afe_param_v2 {
	__le32 module;
	__le32 param;
	__le16 size;
	__le16 reserved;
} __packed;

struct q6afe_param_v3 {
	__le32 module;
	__le16 instance;
	__le16 reserved;
	__le32 param;
	__le32 size;
} __packed;

struct q6afe_vi_feedback_path {
	__le32 minor;
	__le32 destination;
	__le32 channels;
	__le32 channel_info[4];
	/* The vendor speaker protection union carries one more word. */
	__le32 reserved;
} __packed;

enum q6afe_quat_rx_state {
	Q6AFE_QUAT_RX_IDLE,
	Q6AFE_QUAT_RX_RECEIVER_CONFIGURED,
	Q6AFE_QUAT_RX_RECEIVER_STARTED,
	Q6AFE_QUAT_RX_SPEAKER_CALIBRATED,
};

struct q6afe {
	struct apr_device *apr;
	struct device *dev;
	struct q6core_svc_api_info ainfo;
	struct mutex lock;
	struct aprv2_ibasic_rsp_result_t result;
	uint32_t vote_result;
	wait_queue_head_t wait;
	struct list_head port_list;
	spinlock_t port_list_lock;
	struct device *dma_dev;
	struct list_head cal_slots;
	struct list_head cal_topologies;
	struct list_head cal_hw_delays;
	struct q6afe_calibration_reply cal_reply;
	spinlock_t cal_lock; /* Protects the active calibration reply. */
	bool quat_vi_connected;
	bool nxp_tx_calibrated;
	bool nxp_tx_started;
	enum q6afe_quat_rx_state quat_rx_state;
	bool nxp_rx_instance_id;
	bool offline;
};

static struct apr_driver qcom_q6afe_driver;
static atomic_t q6afe_cal_sequence = ATOMIC_INIT(0);

struct afe_port_cmd_device_start {
	u16 port_id;
	u16 reserved;
} __packed;

struct afe_port_cmd_device_stop {
	u16 port_id;
	u16 reserved;
/* Reserved for 32-bit alignment. This field must be set to 0.*/
} __packed;

struct afe_port_param_data_v2 {
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
} __packed;

struct afe_svc_cmd_set_param {
	uint32_t payload_size;
	uint32_t payload_address_lsw;
	uint32_t payload_address_msw;
	uint32_t mem_map_handle;
} __packed;

struct afe_port_cmd_set_param_v2 {
	u16 port_id;
	u16 payload_size;
	u32 payload_address_lsw;
	u32 payload_address_msw;
	u32 mem_map_handle;
} __packed;

struct afe_param_id_hdmi_multi_chan_audio_cfg {
	u32 hdmi_cfg_minor_version;
	u16 datatype;
	u16 channel_allocation;
	u32 sample_rate;
	u16 bit_width;
	u16 reserved;
} __packed;

struct afe_param_id_slimbus_cfg {
	u32                  sb_cfg_minor_version;
/* Minor version used for tracking the version of the SLIMBUS
 * configuration interface.
 * Supported values: #AFE_API_VERSION_SLIMBUS_CONFIG
 */

	u16                  slimbus_dev_id;
/* SLIMbus hardware device ID, which is required to handle
 * multiple SLIMbus hardware blocks.
 * Supported values: - #AFE_SLIMBUS_DEVICE_1 - #AFE_SLIMBUS_DEVICE_2
 */
	u16                  bit_width;
/* Bit width of the sample.
 * Supported values: 16, 24
 */
	u16                  data_format;
/* Data format supported by the SLIMbus hardware. The default is
 * 0 (#AFE_SB_DATA_FORMAT_NOT_INDICATED), which indicates the
 * hardware does not perform any format conversions before the data
 * transfer.
 */
	u16                  num_channels;
/* Number of channels.
 * Supported values: 1 to #AFE_PORT_MAX_AUDIO_CHAN_CNT
 */
	u8  shared_ch_mapping[AFE_PORT_MAX_AUDIO_CHAN_CNT];
/* Mapping of shared channel IDs (128 to 255) to which the
 * master port is to be connected.
 * Shared_channel_mapping[i] represents the shared channel assigned
 * for audio channel i in multichannel audio data.
 */
	u32              sample_rate;
/* Sampling rate of the port.
 * Supported values:
 * - #AFE_PORT_SAMPLE_RATE_8K
 * - #AFE_PORT_SAMPLE_RATE_16K
 * - #AFE_PORT_SAMPLE_RATE_48K
 * - #AFE_PORT_SAMPLE_RATE_96K
 * - #AFE_PORT_SAMPLE_RATE_192K
 */
} __packed;

struct afe_clk_cfg {
	u32                  i2s_cfg_minor_version;
	u32                  clk_val1;
	u32                  clk_val2;
	u16                  clk_src;
	u16                  clk_root;
	u16                  clk_set_mode;
	u16                  reserved;
} __packed;

struct afe_digital_clk_cfg {
	u32                  i2s_cfg_minor_version;
	u32                  clk_val;
	u16                  clk_root;
	u16                  reserved;
} __packed;

struct afe_param_id_i2s_cfg {
	u32	i2s_cfg_minor_version;
	u16	bit_width;
	u16	channel_mode;
	u16	mono_stereo;
	u16	ws_src;
	u32	sample_rate;
	u16	data_format;
	u16	reserved;
} __packed;

struct afe_param_id_tdm_cfg {
	u32	tdm_cfg_minor_version;
	u32	num_channels;
	u32	sample_rate;
	u32	bit_width;
	u16	data_format;
	u16	sync_mode;
	u16	sync_src;
	u16	nslots_per_frame;
	u16	ctrl_data_out_enable;
	u16	ctrl_invert_sync_pulse;
	u16	ctrl_sync_data_delay;
	u16	slot_width;
	u32	slot_mask;
} __packed;

struct afe_param_id_cdc_dma_cfg {
	u32	cdc_dma_cfg_minor_version;
	u32	sample_rate;
	u16	bit_width;
	u16	data_format;
	u16	num_channels;
	u16	active_channels_mask;
} __packed;

struct afe_param_id_usb_cfg {
/* Minor version used for tracking USB audio device configuration.
 * Supported values: AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG
 */
	u32	cfg_minor_version;
/* Sampling rate of the port.
 * Supported values:
 * - AFE_PORT_SAMPLE_RATE_8K
 * - AFE_PORT_SAMPLE_RATE_11025
 * - AFE_PORT_SAMPLE_RATE_12K
 * - AFE_PORT_SAMPLE_RATE_16K
 * - AFE_PORT_SAMPLE_RATE_22050
 * - AFE_PORT_SAMPLE_RATE_24K
 * - AFE_PORT_SAMPLE_RATE_32K
 * - AFE_PORT_SAMPLE_RATE_44P1K
 * - AFE_PORT_SAMPLE_RATE_48K
 * - AFE_PORT_SAMPLE_RATE_96K
 * - AFE_PORT_SAMPLE_RATE_192K
 */
	u32	sample_rate;
/* Bit width of the sample.
 * Supported values: 16, 24
 */
	u16	bit_width;
/* Number of channels.
 * Supported values: 1 and 2
 */
	u16	num_channels;
/* Data format supported by the USB. The supported value is
 * 0 (#AFE_USB_AUDIO_DATA_FORMAT_LINEAR_PCM).
 */
	u16	data_format;
/* this field must be 0 */
	u16	reserved;
/* device token of actual end USB audio device */
	u32	dev_token;
/* endianness of this interface */
	u32	endian;
/* service interval */
	u32	service_interval;
} __packed;

/**
 * struct afe_param_id_usb_audio_dev_params
 * @cfg_minor_version: Minor version used for tracking USB audio device
 * configuration.
 * Supported values:
 *     AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG
 * @dev_token: device token of actual end USB audio device
 **/
struct afe_param_id_usb_audio_dev_params {
	u32	cfg_minor_version;
	u32	dev_token;
} __packed;

/**
 * struct afe_param_id_usb_audio_dev_lpcm_fmt
 * @cfg_minor_version: Minor version used for tracking USB audio device
 * configuration.
 * Supported values:
 *     AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG
 * @endian: endianness of this interface
 **/
struct afe_param_id_usb_audio_dev_lpcm_fmt {
	u32	cfg_minor_version;
	u32	endian;
} __packed;

#define AFE_PARAM_ID_USB_AUDIO_SVC_INTERVAL     0x000102B7

/**
 * struct afe_param_id_usb_audio_svc_interval
 * @cfg_minor_version: Minor version used for tracking USB audio device
 * configuration.
 * Supported values:
 *     AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG
 * @svc_interval: service interval
 **/
struct afe_param_id_usb_audio_svc_interval {
	u32	cfg_minor_version;
	u32	svc_interval;
} __packed;

struct q6afe_pseudo_config {
	__le32 version;
	__le16 bit_width;
	__le16 channels;
	__le16 format;
	__le16 timing;
	__le32 rate;
} __packed;

union afe_port_config {
	struct afe_param_id_hdmi_multi_chan_audio_cfg hdmi_multi_ch;
	struct afe_param_id_slimbus_cfg           slim_cfg;
	struct afe_param_id_i2s_cfg	i2s_cfg;
	struct afe_param_id_tdm_cfg	tdm_cfg;
	struct afe_param_id_cdc_dma_cfg	dma_cfg;
	struct afe_param_id_usb_cfg usb_cfg;
	struct q6afe_proxy_config proxy_cfg;
	struct q6afe_pseudo_config pseudo_cfg;
} __packed;


struct afe_clk_set {
	uint32_t clk_set_minor_version;
	uint32_t clk_id;
	uint32_t clk_freq_in_hz;
	uint16_t clk_attri;
	uint16_t clk_root;
	uint32_t enable;
};

struct afe_param_id_slot_mapping_cfg {
	u32	minor_version;
	u16	num_channels;
	u16	bitwidth;
	u32	data_align_type;
	u16	ch_mapping[AFE_PORT_MAX_AUDIO_CHAN_CNT];
} __packed;

struct q6afe_port {
	wait_queue_head_t wait;
	union afe_port_config port_cfg;
	struct afe_param_id_slot_mapping_cfg *scfg;
	struct aprv2_ibasic_rsp_result_t result;
	int token;
	int id;
	int cfg_type;
	u16 mad_mode;
	bool mad_instance;
	bool mad_active;
	struct q6afe *afe;
	struct q6afe_proxy_events __rcu *proxy_events;
	struct kref refcount;
	struct list_head node;
};

struct afe_cmd_remote_lpass_core_hw_vote_request {
	uint32_t  hw_block_id;
	char client_name[8];
} __packed;

struct afe_cmd_remote_lpass_core_hw_devote_request {
	uint32_t  hw_block_id;
	uint32_t client_handle;
} __packed;



struct afe_port_map {
	int port_id;
	int token;
	int is_rx;
	int is_dig_pcm;
};

/*
 * Mapping between Virtual Port IDs to DSP AFE Port ID
 * On B Family SoCs DSP Port IDs are consistent across multiple SoCs
 * on A Family SoCs DSP port IDs are same as virtual Port IDs.
 */

static struct afe_port_map port_maps[AFE_PORT_MAX] = {
	[HDMI_RX] = { AFE_PORT_ID_MULTICHAN_HDMI_RX, HDMI_RX, 1, 1},
	[SLIMBUS_0_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_0_RX,
				SLIMBUS_0_RX, 1, 1},
	[SLIMBUS_1_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_1_RX,
				SLIMBUS_1_RX, 1, 1},
	[SLIMBUS_2_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_RX,
				SLIMBUS_2_RX, 1, 1},
	[SLIMBUS_3_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_3_RX,
				SLIMBUS_3_RX, 1, 1},
	[SLIMBUS_4_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_4_RX,
				SLIMBUS_4_RX, 1, 1},
	[SLIMBUS_5_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_RX,
				SLIMBUS_5_RX, 1, 1},
	[SLIMBUS_6_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_6_RX,
				SLIMBUS_6_RX, 1, 1},
	[SLIMBUS_0_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_0_TX,
				SLIMBUS_0_TX, 0, 1},
	[SLIMBUS_1_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_1_TX,
				SLIMBUS_1_TX, 0, 1},
	[SLIMBUS_2_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_TX,
				SLIMBUS_2_TX, 0, 1},
	[SLIMBUS_3_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_3_TX,
				SLIMBUS_3_TX, 0, 1},
	[SLIMBUS_4_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_4_TX,
				SLIMBUS_4_TX, 0, 1},
	[SLIMBUS_5_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_TX,
				SLIMBUS_5_TX, 0, 1},
	[SLIMBUS_6_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_6_TX,
				SLIMBUS_6_TX, 0, 1},
	[SLIMBUS_7_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_RX,
				SLIMBUS_7_RX, 1, 1},
	[SLIMBUS_7_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_TX,
				SLIMBUS_7_TX, 0, 1},
	[SLIMBUS_8_RX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_8_RX,
				SLIMBUS_8_RX, 1, 1},
	[SLIMBUS_8_TX] = { AFE_PORT_ID_SLIMBUS_MULTI_CHAN_8_TX,
				SLIMBUS_8_TX, 0, 1},
	[PRIMARY_MI2S_RX] = { AFE_PORT_ID_PRIMARY_MI2S_RX,
				PRIMARY_MI2S_RX, 1, 1},
	[PRIMARY_MI2S_TX] = { AFE_PORT_ID_PRIMARY_MI2S_TX,
				PRIMARY_MI2S_RX, 0, 1},
	[SECONDARY_MI2S_RX] = { AFE_PORT_ID_SECONDARY_MI2S_RX,
				SECONDARY_MI2S_RX, 1, 1},
	[SECONDARY_MI2S_TX] = { AFE_PORT_ID_SECONDARY_MI2S_TX,
				SECONDARY_MI2S_TX, 0, 1},
	[TERTIARY_MI2S_RX] = { AFE_PORT_ID_TERTIARY_MI2S_RX,
				TERTIARY_MI2S_RX, 1, 1},
	[TERTIARY_MI2S_TX] = { AFE_PORT_ID_TERTIARY_MI2S_TX,
				TERTIARY_MI2S_TX, 0, 1},
	[QUATERNARY_MI2S_RX] = { AFE_PORT_ID_QUATERNARY_MI2S_RX,
				QUATERNARY_MI2S_RX, 1, 1},
	[QUATERNARY_MI2S_TX] = { AFE_PORT_ID_QUATERNARY_MI2S_TX,
				QUATERNARY_MI2S_TX, 0, 1},
	[QUINARY_MI2S_RX]  =  { AFE_PORT_ID_QUINARY_MI2S_RX,
				QUINARY_MI2S_RX, 1, 1},
	[QUINARY_MI2S_TX] =   { AFE_PORT_ID_QUINARY_MI2S_TX,
				QUINARY_MI2S_TX, 0, 1},
	[SENARY_MI2S_RX]  =  { AFE_PORT_ID_SENARY_MI2S_RX,
				SENARY_MI2S_RX, 1, 1},
	[SENARY_MI2S_TX] =   { AFE_PORT_ID_SENARY_MI2S_TX,
				SENARY_MI2S_TX, 0, 1},
	[PRIMARY_TDM_RX_0] =  { AFE_PORT_ID_PRIMARY_TDM_RX,
				PRIMARY_TDM_RX_0, 1, 1},
	[PRIMARY_TDM_TX_0] =  { AFE_PORT_ID_PRIMARY_TDM_TX,
				PRIMARY_TDM_TX_0, 0, 1},
	[PRIMARY_TDM_RX_1] =  { AFE_PORT_ID_PRIMARY_TDM_RX_1,
				PRIMARY_TDM_RX_1, 1, 1},
	[PRIMARY_TDM_TX_1] =  { AFE_PORT_ID_PRIMARY_TDM_TX_1,
				PRIMARY_TDM_TX_1, 0, 1},
	[PRIMARY_TDM_RX_2] =  { AFE_PORT_ID_PRIMARY_TDM_RX_2,
				PRIMARY_TDM_RX_2, 1, 1},
	[PRIMARY_TDM_TX_2] =  { AFE_PORT_ID_PRIMARY_TDM_TX_2,
				PRIMARY_TDM_TX_2, 0, 1},
	[PRIMARY_TDM_RX_3] =  { AFE_PORT_ID_PRIMARY_TDM_RX_3,
				PRIMARY_TDM_RX_3, 1, 1},
	[PRIMARY_TDM_TX_3] =  { AFE_PORT_ID_PRIMARY_TDM_TX_3,
				PRIMARY_TDM_TX_3, 0, 1},
	[PRIMARY_TDM_RX_4] =  { AFE_PORT_ID_PRIMARY_TDM_RX_4,
				PRIMARY_TDM_RX_4, 1, 1},
	[PRIMARY_TDM_TX_4] =  { AFE_PORT_ID_PRIMARY_TDM_TX_4,
				PRIMARY_TDM_TX_4, 0, 1},
	[PRIMARY_TDM_RX_5] =  { AFE_PORT_ID_PRIMARY_TDM_RX_5,
				PRIMARY_TDM_RX_5, 1, 1},
	[PRIMARY_TDM_TX_5] =  { AFE_PORT_ID_PRIMARY_TDM_TX_5,
				PRIMARY_TDM_TX_5, 0, 1},
	[PRIMARY_TDM_RX_6] =  { AFE_PORT_ID_PRIMARY_TDM_RX_6,
				PRIMARY_TDM_RX_6, 1, 1},
	[PRIMARY_TDM_TX_6] =  { AFE_PORT_ID_PRIMARY_TDM_TX_6,
				PRIMARY_TDM_TX_6, 0, 1},
	[PRIMARY_TDM_RX_7] =  { AFE_PORT_ID_PRIMARY_TDM_RX_7,
				PRIMARY_TDM_RX_7, 1, 1},
	[PRIMARY_TDM_TX_7] =  { AFE_PORT_ID_PRIMARY_TDM_TX_7,
				PRIMARY_TDM_TX_7, 0, 1},
	[SECONDARY_TDM_RX_0] =  { AFE_PORT_ID_SECONDARY_TDM_RX,
				SECONDARY_TDM_RX_0, 1, 1},
	[SECONDARY_TDM_TX_0] =  { AFE_PORT_ID_SECONDARY_TDM_TX,
				SECONDARY_TDM_TX_0, 0, 1},
	[SECONDARY_TDM_RX_1] =  { AFE_PORT_ID_SECONDARY_TDM_RX_1,
				SECONDARY_TDM_RX_1, 1, 1},
	[SECONDARY_TDM_TX_1] =  { AFE_PORT_ID_SECONDARY_TDM_TX_1,
				SECONDARY_TDM_TX_1, 0, 1},
	[SECONDARY_TDM_RX_2] =  { AFE_PORT_ID_SECONDARY_TDM_RX_2,
				SECONDARY_TDM_RX_2, 1, 1},
	[SECONDARY_TDM_TX_2] =  { AFE_PORT_ID_SECONDARY_TDM_TX_2,
				SECONDARY_TDM_TX_2, 0, 1},
	[SECONDARY_TDM_RX_3] =  { AFE_PORT_ID_SECONDARY_TDM_RX_3,
				SECONDARY_TDM_RX_3, 1, 1},
	[SECONDARY_TDM_TX_3] =  { AFE_PORT_ID_SECONDARY_TDM_TX_3,
				SECONDARY_TDM_TX_3, 0, 1},
	[SECONDARY_TDM_RX_4] =  { AFE_PORT_ID_SECONDARY_TDM_RX_4,
				SECONDARY_TDM_RX_4, 1, 1},
	[SECONDARY_TDM_TX_4] =  { AFE_PORT_ID_SECONDARY_TDM_TX_4,
				SECONDARY_TDM_TX_4, 0, 1},
	[SECONDARY_TDM_RX_5] =  { AFE_PORT_ID_SECONDARY_TDM_RX_5,
				SECONDARY_TDM_RX_5, 1, 1},
	[SECONDARY_TDM_TX_5] =  { AFE_PORT_ID_SECONDARY_TDM_TX_5,
				SECONDARY_TDM_TX_5, 0, 1},
	[SECONDARY_TDM_RX_6] =  { AFE_PORT_ID_SECONDARY_TDM_RX_6,
				SECONDARY_TDM_RX_6, 1, 1},
	[SECONDARY_TDM_TX_6] =  { AFE_PORT_ID_SECONDARY_TDM_TX_6,
				SECONDARY_TDM_TX_6, 0, 1},
	[SECONDARY_TDM_RX_7] =  { AFE_PORT_ID_SECONDARY_TDM_RX_7,
				SECONDARY_TDM_RX_7, 1, 1},
	[SECONDARY_TDM_TX_7] =  { AFE_PORT_ID_SECONDARY_TDM_TX_7,
				SECONDARY_TDM_TX_7, 0, 1},
	[TERTIARY_TDM_RX_0] =  { AFE_PORT_ID_TERTIARY_TDM_RX,
				TERTIARY_TDM_RX_0, 1, 1},
	[TERTIARY_TDM_TX_0] =  { AFE_PORT_ID_TERTIARY_TDM_TX,
				TERTIARY_TDM_TX_0, 0, 1},
	[TERTIARY_TDM_RX_1] =  { AFE_PORT_ID_TERTIARY_TDM_RX_1,
				TERTIARY_TDM_RX_1, 1, 1},
	[TERTIARY_TDM_TX_1] =  { AFE_PORT_ID_TERTIARY_TDM_TX_1,
				TERTIARY_TDM_TX_1, 0, 1},
	[TERTIARY_TDM_RX_2] =  { AFE_PORT_ID_TERTIARY_TDM_RX_2,
				TERTIARY_TDM_RX_2, 1, 1},
	[TERTIARY_TDM_TX_2] =  { AFE_PORT_ID_TERTIARY_TDM_TX_2,
				TERTIARY_TDM_TX_2, 0, 1},
	[TERTIARY_TDM_RX_3] =  { AFE_PORT_ID_TERTIARY_TDM_RX_3,
				TERTIARY_TDM_RX_3, 1, 1},
	[TERTIARY_TDM_TX_3] =  { AFE_PORT_ID_TERTIARY_TDM_TX_3,
				TERTIARY_TDM_TX_3, 0, 1},
	[TERTIARY_TDM_RX_4] =  { AFE_PORT_ID_TERTIARY_TDM_RX_4,
				TERTIARY_TDM_RX_4, 1, 1},
	[TERTIARY_TDM_TX_4] =  { AFE_PORT_ID_TERTIARY_TDM_TX_4,
				TERTIARY_TDM_TX_4, 0, 1},
	[TERTIARY_TDM_RX_5] =  { AFE_PORT_ID_TERTIARY_TDM_RX_5,
				TERTIARY_TDM_RX_5, 1, 1},
	[TERTIARY_TDM_TX_5] =  { AFE_PORT_ID_TERTIARY_TDM_TX_5,
				TERTIARY_TDM_TX_5, 0, 1},
	[TERTIARY_TDM_RX_6] =  { AFE_PORT_ID_TERTIARY_TDM_RX_6,
				TERTIARY_TDM_RX_6, 1, 1},
	[TERTIARY_TDM_TX_6] =  { AFE_PORT_ID_TERTIARY_TDM_TX_6,
				TERTIARY_TDM_TX_6, 0, 1},
	[TERTIARY_TDM_RX_7] =  { AFE_PORT_ID_TERTIARY_TDM_RX_7,
				TERTIARY_TDM_RX_7, 1, 1},
	[TERTIARY_TDM_TX_7] =  { AFE_PORT_ID_TERTIARY_TDM_TX_7,
				TERTIARY_TDM_TX_7, 0, 1},
	[QUATERNARY_TDM_RX_0] =  { AFE_PORT_ID_QUATERNARY_TDM_RX,
				QUATERNARY_TDM_RX_0, 1, 1},
	[QUATERNARY_TDM_TX_0] =  { AFE_PORT_ID_QUATERNARY_TDM_TX,
				QUATERNARY_TDM_TX_0, 0, 1},
	[QUATERNARY_TDM_RX_1] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_1,
				QUATERNARY_TDM_RX_1, 1, 1},
	[QUATERNARY_TDM_TX_1] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_1,
				QUATERNARY_TDM_TX_1, 0, 1},
	[QUATERNARY_TDM_RX_2] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_2,
				QUATERNARY_TDM_RX_2, 1, 1},
	[QUATERNARY_TDM_TX_2] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_2,
				QUATERNARY_TDM_TX_2, 0, 1},
	[QUATERNARY_TDM_RX_3] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_3,
				QUATERNARY_TDM_RX_3, 1, 1},
	[QUATERNARY_TDM_TX_3] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_3,
				QUATERNARY_TDM_TX_3, 0, 1},
	[QUATERNARY_TDM_RX_4] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_4,
				QUATERNARY_TDM_RX_4, 1, 1},
	[QUATERNARY_TDM_TX_4] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_4,
				QUATERNARY_TDM_TX_4, 0, 1},
	[QUATERNARY_TDM_RX_5] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_5,
				QUATERNARY_TDM_RX_5, 1, 1},
	[QUATERNARY_TDM_TX_5] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_5,
				QUATERNARY_TDM_TX_5, 0, 1},
	[QUATERNARY_TDM_RX_6] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_6,
				QUATERNARY_TDM_RX_6, 1, 1},
	[QUATERNARY_TDM_TX_6] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_6,
				QUATERNARY_TDM_TX_6, 0, 1},
	[QUATERNARY_TDM_RX_7] =  { AFE_PORT_ID_QUATERNARY_TDM_RX_7,
				QUATERNARY_TDM_RX_7, 1, 1},
	[QUATERNARY_TDM_TX_7] =  { AFE_PORT_ID_QUATERNARY_TDM_TX_7,
				QUATERNARY_TDM_TX_7, 0, 1},
	[QUINARY_TDM_RX_0] =  { AFE_PORT_ID_QUINARY_TDM_RX,
				QUINARY_TDM_RX_0, 1, 1},
	[QUINARY_TDM_TX_0] =  { AFE_PORT_ID_QUINARY_TDM_TX,
				QUINARY_TDM_TX_0, 0, 1},
	[QUINARY_TDM_RX_1] =  { AFE_PORT_ID_QUINARY_TDM_RX_1,
				QUINARY_TDM_RX_1, 1, 1},
	[QUINARY_TDM_TX_1] =  { AFE_PORT_ID_QUINARY_TDM_TX_1,
				QUINARY_TDM_TX_1, 0, 1},
	[QUINARY_TDM_RX_2] =  { AFE_PORT_ID_QUINARY_TDM_RX_2,
				QUINARY_TDM_RX_2, 1, 1},
	[QUINARY_TDM_TX_2] =  { AFE_PORT_ID_QUINARY_TDM_TX_2,
				QUINARY_TDM_TX_2, 0, 1},
	[QUINARY_TDM_RX_3] =  { AFE_PORT_ID_QUINARY_TDM_RX_3,
				QUINARY_TDM_RX_3, 1, 1},
	[QUINARY_TDM_TX_3] =  { AFE_PORT_ID_QUINARY_TDM_TX_3,
				QUINARY_TDM_TX_3, 0, 1},
	[QUINARY_TDM_RX_4] =  { AFE_PORT_ID_QUINARY_TDM_RX_4,
				QUINARY_TDM_RX_4, 1, 1},
	[QUINARY_TDM_TX_4] =  { AFE_PORT_ID_QUINARY_TDM_TX_4,
				QUINARY_TDM_TX_4, 0, 1},
	[QUINARY_TDM_RX_5] =  { AFE_PORT_ID_QUINARY_TDM_RX_5,
				QUINARY_TDM_RX_5, 1, 1},
	[QUINARY_TDM_TX_5] =  { AFE_PORT_ID_QUINARY_TDM_TX_5,
				QUINARY_TDM_TX_5, 0, 1},
	[QUINARY_TDM_RX_6] =  { AFE_PORT_ID_QUINARY_TDM_RX_6,
				QUINARY_TDM_RX_6, 1, 1},
	[QUINARY_TDM_TX_6] =  { AFE_PORT_ID_QUINARY_TDM_TX_6,
				QUINARY_TDM_TX_6, 0, 1},
	[QUINARY_TDM_RX_7] =  { AFE_PORT_ID_QUINARY_TDM_RX_7,
				QUINARY_TDM_RX_7, 1, 1},
	[QUINARY_TDM_TX_7] =  { AFE_PORT_ID_QUINARY_TDM_TX_7,
				QUINARY_TDM_TX_7, 0, 1},
	[DISPLAY_PORT_RX] = { AFE_PORT_ID_HDMI_OVER_DP_RX,
				DISPLAY_PORT_RX, 1, 1},
	[WSA_CODEC_DMA_RX_0] = { AFE_PORT_ID_WSA_CODEC_DMA_RX_0,
				WSA_CODEC_DMA_RX_0, 1, 1},
	[WSA_CODEC_DMA_TX_0] = { AFE_PORT_ID_WSA_CODEC_DMA_TX_0,
				WSA_CODEC_DMA_TX_0, 0, 1},
	[WSA_CODEC_DMA_RX_1] = { AFE_PORT_ID_WSA_CODEC_DMA_RX_1,
				WSA_CODEC_DMA_RX_1, 1, 1},
	[WSA_CODEC_DMA_TX_1] = { AFE_PORT_ID_WSA_CODEC_DMA_TX_1,
				WSA_CODEC_DMA_TX_1, 0, 1},
	[WSA_CODEC_DMA_TX_2] = { AFE_PORT_ID_WSA_CODEC_DMA_TX_2,
				WSA_CODEC_DMA_TX_2, 0, 1},
	[VA_CODEC_DMA_TX_0] = { AFE_PORT_ID_VA_CODEC_DMA_TX_0,
				VA_CODEC_DMA_TX_0, 0, 1},
	[VA_CODEC_DMA_TX_1] = { AFE_PORT_ID_VA_CODEC_DMA_TX_1,
				VA_CODEC_DMA_TX_1, 0, 1},
	[VA_CODEC_DMA_TX_2] = { AFE_PORT_ID_VA_CODEC_DMA_TX_2,
				VA_CODEC_DMA_TX_2, 0, 1},
	[RX_CODEC_DMA_RX_0] = { AFE_PORT_ID_RX_CODEC_DMA_RX_0,
				RX_CODEC_DMA_RX_0, 1, 1},
	[TX_CODEC_DMA_TX_0] = { AFE_PORT_ID_TX_CODEC_DMA_TX_0,
				TX_CODEC_DMA_TX_0, 0, 1},
	[RX_CODEC_DMA_RX_1] = { AFE_PORT_ID_RX_CODEC_DMA_RX_1,
				RX_CODEC_DMA_RX_1, 1, 1},
	[TX_CODEC_DMA_TX_1] = { AFE_PORT_ID_TX_CODEC_DMA_TX_1,
				TX_CODEC_DMA_TX_1, 0, 1},
	[RX_CODEC_DMA_RX_2] = { AFE_PORT_ID_RX_CODEC_DMA_RX_2,
				RX_CODEC_DMA_RX_2, 1, 1},
	[TX_CODEC_DMA_TX_2] = { AFE_PORT_ID_TX_CODEC_DMA_TX_2,
				TX_CODEC_DMA_TX_2, 0, 1},
	[RX_CODEC_DMA_RX_3] = { AFE_PORT_ID_RX_CODEC_DMA_RX_3,
				RX_CODEC_DMA_RX_3, 1, 1},
	[TX_CODEC_DMA_TX_3] = { AFE_PORT_ID_TX_CODEC_DMA_TX_3,
				TX_CODEC_DMA_TX_3, 0, 1},
	[RX_CODEC_DMA_RX_4] = { AFE_PORT_ID_RX_CODEC_DMA_RX_4,
				RX_CODEC_DMA_RX_4, 1, 1},
	[TX_CODEC_DMA_TX_4] = { AFE_PORT_ID_TX_CODEC_DMA_TX_4,
				TX_CODEC_DMA_TX_4, 0, 1},
	[RX_CODEC_DMA_RX_5] = { AFE_PORT_ID_RX_CODEC_DMA_RX_5,
				RX_CODEC_DMA_RX_5, 1, 1},
	[TX_CODEC_DMA_TX_5] = { AFE_PORT_ID_TX_CODEC_DMA_TX_5,
				TX_CODEC_DMA_TX_5, 0, 1},
	[RX_CODEC_DMA_RX_6] = { AFE_PORT_ID_RX_CODEC_DMA_RX_6,
				RX_CODEC_DMA_RX_6, 1, 1},
	[RX_CODEC_DMA_RX_7] = { AFE_PORT_ID_RX_CODEC_DMA_RX_7,
				RX_CODEC_DMA_RX_7, 1, 1},
	[USB_RX] = { AFE_PORT_ID_USB_RX, USB_RX, 1, 1},
	[USB_TX] = { AFE_PORT_ID_USB_TX, USB_TX, 0, 1},
	[LPI_MI2S_RX_0] = { AFE_PORT_ID_INT0_MI2S_RX,
				LPI_MI2S_RX_0, 1, 1},
	[LPI_MI2S_TX_0] = { AFE_PORT_ID_INT0_MI2S_TX,
				LPI_MI2S_TX_0, 0, 1},
	[LPI_MI2S_RX_1] = { AFE_PORT_ID_INT1_MI2S_RX,
				LPI_MI2S_RX_1, 1, 1},
	[LPI_MI2S_TX_1] = { AFE_PORT_ID_INT1_MI2S_TX,
				LPI_MI2S_TX_1, 0, 1},
	[LPI_MI2S_RX_2] = { AFE_PORT_ID_INT2_MI2S_RX,
				LPI_MI2S_RX_2, 1, 1},
	[LPI_MI2S_TX_2] = { AFE_PORT_ID_INT2_MI2S_TX,
				LPI_MI2S_TX_2, 0, 1},
	[LPI_MI2S_RX_3] = { AFE_PORT_ID_INT3_MI2S_RX,
				LPI_MI2S_RX_3, 1, 1},
	[LPI_MI2S_TX_3] = { AFE_PORT_ID_INT3_MI2S_TX,
				LPI_MI2S_TX_3, 0, 1},
	[LPI_MI2S_RX_4] = { AFE_PORT_ID_INT4_MI2S_RX,
				LPI_MI2S_RX_4, 1, 1},
	[LPI_MI2S_TX_4] = { AFE_PORT_ID_INT4_MI2S_TX,
				LPI_MI2S_TX_4, 0, 1},
	[LPI_MI2S_RX_5] = { AFE_PORT_ID_INT5_MI2S_RX,
				LPI_MI2S_RX_5, 1, 1},
	[LPI_MI2S_TX_5] = { AFE_PORT_ID_INT5_MI2S_TX,
				LPI_MI2S_TX_5, 0, 1},
	[LPI_MI2S_RX_6] = { AFE_PORT_ID_INT6_MI2S_RX,
				LPI_MI2S_RX_6, 1, 1},
	[LPI_MI2S_TX_6] = { AFE_PORT_ID_INT6_MI2S_TX,
				LPI_MI2S_TX_6, 0, 1},
	[AFE_PCM_RX] = { AFE_PORT_ID_RT_PROXY_RX, AFE_PCM_RX, 1, 1 },
	[AFE_PCM_TX] = { AFE_PORT_ID_RT_PROXY_TX, AFE_PCM_TX, 0, 1 },
	[VOICE_RECORD_RX] = { AFE_PORT_ID_VOICE_RECORD_RX, VOICE_RECORD_RX, 0, 1 },
	[VOICE_RECORD_TX] = { AFE_PORT_ID_VOICE_RECORD_TX, VOICE_RECORD_TX, 0, 1 },
	[VOICE_PLAYBACK_TX] = { AFE_PORT_ID_VOICE_PLAYBACK_TX, VOICE_PLAYBACK_TX, 1, 1 },
	[VOICE2_PLAYBACK_TX] = { AFE_PORT_ID_VOICE2_PLAYBACK_TX, VOICE2_PLAYBACK_TX, 1, 1 },
};

static void q6afe_port_free(struct kref *ref)
{
	struct q6afe_port *port;
	struct q6afe *afe;

	port = container_of(ref, struct q6afe_port, refcount);
	afe = port->afe;
	scoped_guard(spinlock_irqsave, &afe->port_list_lock)
		list_del(&port->node);
	kfree(port->scfg);
	kfree(port);
}

static struct q6afe_port *q6afe_find_port(struct q6afe *afe, int token)
{
	struct q6afe_port *p;
	struct q6afe_port *ret = NULL;

	guard(spinlock_irqsave)(&afe->port_list_lock);
	list_for_each_entry(p, &afe->port_list, node)
		if (p->token == token) {
			ret = p;
			kref_get(&p->refcount);
			break;
		}

	return ret;
}

static void q6afe_sync_response(struct q6afe *afe, const struct apr_resp_pkt *data)
{
	struct q6afe_calibration_reply *reply = &afe->cal_reply;
	const u8 *payload;
	u32 status;

	guard(spinlock_irqsave)(&afe->cal_lock);
	if (reply->token != data->hdr.token || completion_done(&reply->done))
		return;

	switch (data->hdr.opcode) {
	case AFE_RSP_MAP:
		if (reply->opcode != AFE_CMD_MAP)
			return;
		if (data->payload_size >= (int)sizeof(u32))
			reply->handle = get_unaligned_le32(data->payload);
		if (reply->handle)
			reply->status = 0;
		break;
	case APR_BASIC_RSP_RESULT:
		if (data->payload_size < 2 * (int)sizeof(u32))
			break;
		payload = data->payload;
		if (get_unaligned_le32(payload) != reply->opcode)
			return;
		status = get_unaligned_le32(payload + sizeof(u32));
		if (status == ADSP_EPENDING || (!status && reply->opcode == AFE_CMD_MAP))
			return;
		switch (status) {
		case ADSP_EOK:
			reply->status = 0;
			break;
		case ADSP_EBADPARAM:
		case ADSP_EUNSUPPORTED:
		case ADSP_EVERSION:
		case ADSP_ENORESOURCE:
		case ADSP_ENOMEMORY:
			reply->status = -EINVAL;
			break;
		default:
			reply->status = -EREMOTEIO;
			break;
		}
		break;
	default:
		return;
	}
	complete_all(&reply->done);
}

static int q6afe_send_sync(struct q6afe *afe, struct q6dsp_dma_lease *lease,
			  struct apr_pkt *pkt, u32 *handle, bool *uncertain)
{
	struct q6afe_calibration_reply *reply = &afe->cal_reply;
	int ret;

	lockdep_assert_held(&afe->lock);
	if (READ_ONCE(afe->offline))
		return -ENETRESET;
	pkt->hdr.token = AFE_CAL_TOKEN | atomic_inc_return(&q6afe_cal_sequence);
	scoped_guard(spinlock_irqsave, &afe->cal_lock) {
		reinit_completion(&reply->done);
		reply->token = pkt->hdr.token;
		reply->opcode = pkt->hdr.opcode;
		reply->handle = 0;
		reply->status = -EPROTO;
	}
	ret = lease ? q6dsp_dma_send_packet(lease, afe->apr, pkt) :
		      apr_send_pkt(afe->apr, pkt);
	if (ret >= 0)
		wait_for_completion_timeout(&reply->done, msecs_to_jiffies(TIMEOUT_MS));

	guard(spinlock_irqsave)(&afe->cal_lock);
	if (ret >= 0) {
		ret = completion_done(&reply->done) ? reply->status : -ETIMEDOUT;
		if (handle) {
			*handle = reply->handle;
			*uncertain = ret && ret != -EINVAL;
		}
	}
	reply->token = 0;
	return ret;
}

int q6afe_proxy_map(struct q6afe_port *port, struct q6afe_proxy_buffer *buffer,
		    dma_addr_t iova, size_t bytes)
{
	struct q6afe_map_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = AFE_CMD_MAP,
		},
		.pool = cpu_to_le16(AFE_SHMEM8_4K_POOL),
		.regions = cpu_to_le16(1),
	};
	struct q6afe *afe = port->afe;
	bool uncertain = false;
	phys_addr_t address;
	int ret;

	if (!afe->dma_dev || !bytes || bytes > U32_MAX ||
	    !IS_ALIGNED(bytes, SZ_4K) || !IS_ALIGNED(iova, SZ_4K))
		return -EINVAL;
	if (buffer->lease)
		return -EBUSY;
	ret = q6dsp_dma_encode_address(iova, bytes, &address);
	if (ret)
		return ret;
	buffer->lease = q6dsp_dma_begin_lease(afe->dma_dev);
	if (IS_ERR(buffer->lease)) {
		ret = PTR_ERR(buffer->lease);
		buffer->lease = NULL;
		return ret;
	}

	pkt.addr_lo = cpu_to_le32(lower_32_bits(address));
	pkt.addr_hi = cpu_to_le32(upper_32_bits(address));
	pkt.size = cpu_to_le32(bytes);
	guard(mutex)(&afe->lock);
	ret = q6afe_send_sync(afe, buffer->lease, (struct apr_pkt *)&pkt,
			     &buffer->handle, &uncertain);
	if (ret && !uncertain) {
		q6dsp_dma_release_lease(buffer->lease, NULL);
		buffer->lease = NULL;
		return ret;
	}
	buffer->address = address;
	buffer->bytes = bytes;
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_proxy_map);

int q6afe_proxy_unmap(struct q6afe_port *port, struct q6afe_proxy_buffer *buffer)
{
	struct q6afe_unmap_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = AFE_CMD_UNMAP,
		},
		.handle = cpu_to_le32(buffer->handle),
	};
	struct q6afe *afe = port->afe;
	int ret;

	if (!buffer->lease)
		return 0;
	if (!buffer->handle)
		return -ETIMEDOUT;
	guard(mutex)(&afe->lock);
	ret = q6afe_send_sync(afe, buffer->lease, (struct apr_pkt *)&pkt, NULL, NULL);
	if (ret)
		return ret;
	q6dsp_dma_release_lease(buffer->lease, NULL);
	*buffer = (struct q6afe_proxy_buffer) {};
	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_proxy_unmap);

static int q6afe_proxy_subscription(struct q6afe_port *port, u32 opcode)
{
	struct q6afe_proxy_subscription pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.src_port = 1,
			.dest_port = 1,
			.opcode = opcode,
		},
		.port = cpu_to_le16(port->id),
	};

	return q6afe_send_sync(port->afe, NULL, (struct apr_pkt *)&pkt, NULL, NULL);
}

int q6afe_proxy_subscribe(struct q6afe_port *port, struct q6afe_proxy_events *events)
{
	struct q6afe *afe = port->afe;
	int ret;

	scoped_guard(mutex, &afe->lock) {
		if (rcu_access_pointer(port->proxy_events))
			return -EBUSY;
		rcu_assign_pointer(port->proxy_events, events);
		ret = q6afe_proxy_subscription(port, AFE_PROXY_REGISTER);
		if (ret) {
			rcu_assign_pointer(port->proxy_events, NULL);
			q6afe_proxy_subscription(port, AFE_PROXY_UNREGISTER);
		}
	}
	if (ret)
		synchronize_rcu();

	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_proxy_subscribe);

int q6afe_proxy_unsubscribe(struct q6afe_port *port)
{
	struct q6afe *afe = port->afe;
	int ret;

	scoped_guard(mutex, &afe->lock) {
		rcu_assign_pointer(port->proxy_events, NULL);
		ret = q6afe_proxy_subscription(port, AFE_PROXY_UNREGISTER);
	}
	synchronize_rcu();
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_proxy_unsubscribe);

int q6afe_proxy_start(struct q6afe_port *port, unsigned int rate,
		      unsigned int channels, unsigned int period_bytes)
{
	port->port_cfg.proxy_cfg = (struct q6afe_proxy_config) {
		.version = cpu_to_le32(1),
		.bit_width = cpu_to_le16(16),
		.interleaved = cpu_to_le16(1),
		.frame_size = cpu_to_le16(period_bytes),
		.jitter_allowance = cpu_to_le16(period_bytes / 2),
		.sample_rate = cpu_to_le32(rate),
		.num_channels = cpu_to_le16(channels),
	};

	return q6afe_port_start(port, NULL);
}
EXPORT_SYMBOL_GPL(q6afe_proxy_start);

u32 q6afe_proxy_next_token(void)
{
	return AFE_PROXY_TOKEN | (atomic_inc_return(&q6afe_cal_sequence) & (AFE_PROXY_TOKEN - 1));
}
EXPORT_SYMBOL_GPL(q6afe_proxy_next_token);

int q6afe_proxy_transfer(struct q6afe_port *port, const struct q6afe_proxy_buffer *buffer,
			 size_t offset, size_t bytes, u32 token)
{
	bool playback = port->id == AFE_PORT_ID_RT_PROXY_TX;
	struct q6afe_proxy_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.token = token,
			.opcode = playback ? AFE_PROXY_WRITE : AFE_PROXY_READ,
		},
		.port = cpu_to_le16(port->id),
		.handle = cpu_to_le32(buffer->handle),
	};
	phys_addr_t address;
	int ret;

	if (!buffer->handle || !bytes || offset > buffer->bytes ||
	    bytes > buffer->bytes - offset)
		return -EINVAL;
	address = buffer->address + offset;
	pkt.addr_lo = cpu_to_le32(lower_32_bits(address));
	pkt.addr_hi = cpu_to_le32(upper_32_bits(address));
	pkt.bytes = cpu_to_le32(bytes);

	ret = q6dsp_dma_send_packet(buffer->lease, port->afe->apr, (struct apr_pkt *)&pkt);
	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(q6afe_proxy_transfer);

static struct q6afe_calibration_slot *q6afe_calibration_slot(struct q6afe *afe,
					   enum q6afe_calibration_type type, u32 slot)
{
	struct q6afe_calibration_slot *cal;

	lockdep_assert_held(&afe->lock);
	list_for_each_entry(cal, &afe->cal_slots, node)
		if (cal->type == type && cal->slot == slot)
			return cal;
	return NULL;
}

/**
 * q6afe_map_calibration() - Map a calibration allocation in the AFE service
 * @dev: bound native AFE service device held by the caller
 * @type: AFE calibration type
 * @slot: calibration buffer number from the loader
 * @dmabuf: borrowed DMA-BUF, retained by the mapped slot
 *
 * Return: zero on success or a negative errno.
 */
static int q6afe_map_cal_slot_locked(struct q6afe *afe,
				     struct q6afe_calibration_slot *cal)
{
	struct q6afe_map_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = AFE_CMD_MAP,
		},
		.pool = cpu_to_le16(AFE_SHMEM8_4K_POOL),
		.regions = cpu_to_le16(1),
	};
	struct q6dsp_dma_lease *lease;
	bool uncertain = false;
	phys_addr_t addr;
	u32 handle;
	int ret;

	lockdep_assert_held(&afe->lock);
	if (cal->lease)
		return 0;
	if (!cal->dmabuf)
		return -ENOENT;
	ret = dma_buf_begin_cpu_access(cal->dmabuf, DMA_TO_DEVICE);
	if (ret)
		return ret;
	ret = dma_buf_end_cpu_access(cal->dmabuf, DMA_TO_DEVICE);
	if (ret)
		return ret;
	lease = q6dsp_dma_import_buffer(afe->dma_dev, cal->dmabuf, &addr);
	if (IS_ERR(lease))
		return PTR_ERR(lease);
	if (!IS_ALIGNED(addr, SZ_4K)) {
		q6dsp_dma_release_buffer(lease, false);
		return -ERANGE;
	}
	pkt.addr_lo = cpu_to_le32(lower_32_bits(addr));
	pkt.addr_hi = cpu_to_le32(upper_32_bits(addr));
	pkt.size = cpu_to_le32(cal->dmabuf->size);
	ret = q6afe_send_sync(afe, lease, (struct apr_pkt *)&pkt,
			      &handle, &uncertain);
	if (ret) {
		q6dsp_dma_release_buffer(lease, uncertain);
		return ret;
	}
	cal->lease = lease;
	cal->address = addr;
	cal->handle = handle;
	return 0;
}

int q6afe_map_calibration(struct device *dev, enum q6afe_calibration_type type, u32 slot,
			 struct dma_buf *dmabuf)
{
	struct q6afe_calibration_slot *cal __free(kfree) = NULL;
	struct q6afe *afe;
	int ret;

	if (type > Q6AFE_CAL_LSM_TX || !dmabuf || !dmabuf->size || dmabuf->size > U32_MAX ||
	    !IS_ALIGNED(dmabuf->size, SZ_4K))
		return -EINVAL;
	guard(device)(dev);
	if (dev->driver != &qcom_q6afe_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	afe = dev_get_drvdata(dev);
	if (!afe->dma_dev)
		return -EOPNOTSUPP;
	guard(mutex)(&afe->lock);
	if (q6afe_calibration_slot(afe, type, slot))
		return -EBUSY;
	cal = kzalloc_obj(*cal);
	if (!cal)
		return -ENOMEM;
	cal->dmabuf = dmabuf;
	ret = q6afe_map_cal_slot_locked(afe, cal);
	if (ret)
		return ret;
	get_dma_buf(dmabuf);
	cal->type = type;
	cal->slot = slot;
	cal->capacity = dmabuf->size;
	list_add_tail(&cal->node, &afe->cal_slots);
	retain_and_null_ptr(cal);
	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_map_calibration);

/**
 * q6afe_unmap_calibration() - Release one AFE calibration allocation
 * @dev: bound native AFE service device held by the caller
 * @type: AFE calibration type
 * @slot: calibration buffer number from the loader
 *
 * Return: zero after acknowledged unmap, or a negative errno. A mapping
 * with unconfirmed DSP ownership is retained until LPASS shuts down.
 */
int q6afe_unmap_calibration(struct device *dev, enum q6afe_calibration_type type, u32 slot)
{
	struct q6afe_unmap_packet pkt = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(pkt),
			.opcode = AFE_CMD_UNMAP,
		},
	};
	struct q6afe_calibration_slot *cal;
	struct q6afe *afe;
	int ret;

	guard(device)(dev);
	if (dev->driver != &qcom_q6afe_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	afe = dev_get_drvdata(dev);
	guard(mutex)(&afe->lock);
	cal = q6afe_calibration_slot(afe, type, slot);
	if (!cal)
		return -ENOENT;
	ret = 0;
	if (cal->lease) {
		pkt.handle = cpu_to_le32(cal->handle);
		ret = q6afe_send_sync(afe, cal->lease, (struct apr_pkt *)&pkt, NULL, NULL);
		q6dsp_dma_release_buffer(cal->lease, ret != 0);
	}
	if (cal->dmabuf)
		dma_buf_put(cal->dmabuf);
	list_del(&cal->node);
	kfree(cal);
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_unmap_calibration);

/**
 * q6afe_set_common_calibration() - Publish a synchronized AFE table
 * @dev: native AFE APR device held by the caller
 * @type: common or Listen calibration type
 * @slot: the loader's mapped slot
 * @acdb_id: ACDB device selected by the loader
 * @rate: hardware port sample rate
 * @instance_id_supported: parameter format selected by the HAL
 * @size: populated byte count, or zero for an empty table
 *
 * Return: zero on success or a negative errno.
 */
int q6afe_set_common_calibration(struct device *dev, enum q6afe_calibration_type type, u32 slot,
				u32 acdb_id, u32 rate, bool instance_id_supported, u32 size)
{
	struct q6afe_calibration_slot *cal;
	struct q6afe *afe;

	if (type != Q6AFE_CAL_COMMON_RX && type != Q6AFE_CAL_COMMON_TX && type != Q6AFE_CAL_LSM_TX)
		return -EINVAL;
	if (size && (!acdb_id || !rate || !IS_ALIGNED(size, sizeof(u32)) ||
	    (!instance_id_supported && size > U16_MAX)))
		return -EINVAL;
	guard(device)(dev);
	if (dev->driver != &qcom_q6afe_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	afe = dev_get_drvdata(dev);
	guard(mutex)(&afe->lock);
	cal = q6afe_calibration_slot(afe, type, slot);
	if (!cal)
		return -ENOENT;
	if (size > cal->capacity)
		return -EMSGSIZE;
	cal->acdb_id = acdb_id;
	cal->rate = rate;
	cal->size = size;
	cal->instance_id_supported = instance_id_supported;
	list_move_tail(&cal->node, &afe->cal_slots);
	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_set_common_calibration);

/**
 * q6afe_set_device_topology() - Publish a topology for an ACDB device
 * @dev: native AFE APR device held by the caller
 * @slot: the loader's metadata slot
 * @capture: true for a capture topology
 * @acdb_id: ACDB device identifier
 * @topology: registered DSP topology identifier
 * @listen: topology metadata from the Listen calibration table
 *
 * Return: zero on success or a negative errno.
 */
int q6afe_set_device_topology(struct device *dev, u32 slot, bool capture, u32 acdb_id,
			      u32 topology, bool listen)
{
	struct q6afe_calibration_topology *entry, *selected = NULL;
	struct q6afe *afe;

	if (!acdb_id || (!topology && !listen) || (listen && !capture))
		return -EINVAL;
	guard(device)(dev);
	if (dev->driver != &qcom_q6afe_driver.driver || !device_is_bound(dev))
		return -ENODEV;
	afe = dev_get_drvdata(dev);
	guard(mutex)(&afe->lock);
	list_for_each_entry(entry, &afe->cal_topologies, node) {
		if (entry->slot == slot && entry->listen == listen) {
			selected = entry;
			break;
		}
	}
	if (!topology) {
		if (selected) {
			list_del(&selected->node);
			kfree(selected);
		}
		return 0;
	}
	if (!selected) {
		selected = kzalloc_obj(*selected);
		if (!selected)
			return -ENOMEM;
		selected->slot = slot;
		list_add_tail(&selected->node, &afe->cal_topologies);
	}
	selected->capture = capture;
	selected->listen = listen;
	selected->acdb_id = acdb_id;
	selected->topology = topology;
	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_set_device_topology);

int q6afe_set_device_hw_delay(struct device *dev, u32 slot, bool capture, u32 acdb_id,
			      const struct q6afe_hw_delay_entry *entries, size_t count)
{
	struct q6afe_calibration_hw_delay *entry, *selected = NULL;
	struct q6afe_hw_delay_entry *copy = NULL;
	struct q6afe *afe;

	if (count && (!acdb_id || !entries))
		return -EINVAL;
	if (count) {
		copy = kmemdup_array(entries, count, sizeof(*copy), GFP_KERNEL);
		if (!copy)
			return -ENOMEM;
	}
	guard(device)(dev);
	if (dev->driver != &qcom_q6afe_driver.driver || !device_is_bound(dev)) {
		kfree(copy);
		return -ENODEV;
	}
	afe = dev_get_drvdata(dev);
	guard(mutex)(&afe->lock);
	list_for_each_entry(entry, &afe->cal_hw_delays, node) {
		if (entry->slot == slot) {
			selected = entry;
			break;
		}
	}
	if (!count) {
		if (selected) {
			list_del(&selected->node);
			kfree(selected->entries);
			kfree(selected);
		}
		return 0;
	}
	if (!selected) {
		selected = kzalloc_obj(*selected);
		if (!selected) {
			kfree(copy);
			return -ENOMEM;
		}
		selected->slot = slot;
		list_add_tail(&selected->node, &afe->cal_hw_delays);
	} else {
		kfree(selected->entries);
	}
	selected->capture = capture;
	selected->acdb_id = acdb_id;
	selected->entries = copy;
	selected->count = count;
	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_set_device_hw_delay);

static size_t q6afe_calibration_packet(struct q6afe_calibration_packet *packet, u16 port,
				       bool instance_id_supported, u32 size)
{
	packet->hdr.hdr_field = APR_SEQ_CMD_HDR_FIELD;
	packet->port = cpu_to_le16(port);
	if (instance_id_supported) {
		packet->hdr.opcode = AFE_PORT_CMD_SET_PARAM_V3;
		packet->size_v3 = cpu_to_le32(size);
		return sizeof(*packet);
	}
	packet->hdr.opcode = AFE_PORT_CMD_SET_PARAM_V2;
	packet->size_v2 = cpu_to_le16(size);
	return offsetof(typeof(*packet), size_v3);
}

static int q6afe_set_inband_param(struct q6afe *afe, struct q6dsp_dma_lease *lease, u16 port,
				  bool instance_id_supported, u32 module, u32 id,
				  const void *data, size_t size)
{
	size_t header_size = instance_id_supported ? sizeof(struct q6afe_param_v3) :
						     sizeof(struct q6afe_param_v2);
	struct q6afe_calibration_packet *packet __free(kfree) = NULL;
	size_t offset;
	u8 *payload;

	packet = kzalloc(sizeof(*packet) + header_size + size, GFP_KERNEL);
	if (!packet)
		return -ENOMEM;

	offset = q6afe_calibration_packet(packet, port, instance_id_supported, header_size + size);
	payload = (u8 *)packet + offset;
	if (instance_id_supported) {
		const struct q6afe_param_v3 param = {
			.module = cpu_to_le32(module),
			.param = cpu_to_le32(id),
			.size = cpu_to_le32(size),
		};

		memcpy(payload, &param, sizeof(param));
	} else {
		const struct q6afe_param_v2 param = {
			.module = cpu_to_le32(module),
			.param = cpu_to_le32(id),
			.size = cpu_to_le16(size),
		};

		memcpy(payload, &param, sizeof(param));
	}
	memcpy(payload + header_size, data, size);
	packet->hdr.pkt_size = offset + header_size + size;
	return q6afe_send_sync(afe, lease, (struct apr_pkt *)packet, NULL, NULL);
}

struct q6afe_cdc_register {
	__le32 version;
	__le32 address;
	__le32 field;
	__le32 mask;
	__le16 bits;
	__le16 scale;
};

#define TAVIL_MAD_REGISTER(addr, field, mask, scale) \
	{ cpu_to_le32(1), cpu_to_le32(0x800 + (addr)), cpu_to_le32(field), \
	  cpu_to_le32(mask), cpu_to_le16(8), cpu_to_le16(scale) }

/* WCD934x legacy register fields consumed by the AFE hardware MAD service. */
static const struct q6afe_cdc_register q6afe_tavil_mad_registers[] = {
	TAVIL_MAD_REGISTER(0x281, 4, 0x01, 0),
	TAVIL_MAD_REGISTER(0x285, 7, 0x0f, 0),
	TAVIL_MAD_REGISTER(0x286, 10, 0x01, 0),
	TAVIL_MAD_REGISTER(0x401, 13, 0x02, 0),
	TAVIL_MAD_REGISTER(0x424, 18, 0x01, 0),
	TAVIL_MAD_REGISTER(0x42c, 23, 0x01, 0),
	TAVIL_MAD_REGISTER(0x434, 28, 0x01, 0),
	TAVIL_MAD_REGISTER(0x050, 33, 0x1e, 1),
	TAVIL_MAD_REGISTER(0x050, 34, 0x01, 1),
	TAVIL_MAD_REGISTER(0x040, 35, 0x1e, 1),
	TAVIL_MAD_REGISTER(0x040, 36, 0x01, 1),
	TAVIL_MAD_REGISTER(0xa0b, 41, 0x04, 0),
	TAVIL_MAD_REGISTER(0xa0b, 42, 0x08, 0),
	TAVIL_MAD_REGISTER(0xa0e, 43, 0xff, 0),
	TAVIL_MAD_REGISTER(0x100, 37, 0xff, 4),
	TAVIL_MAD_REGISTER(0x101, 38, 0xff, 4),
	TAVIL_MAD_REGISTER(0x180, 39, 0xff, 4),
	TAVIL_MAD_REGISTER(0x181, 40, 0xff, 4),
};

static int q6afe_mad_service_param(struct q6afe *afe, bool instance_id, u32 param_id,
				     const void *data, size_t size)
{
	struct {
		struct apr_hdr hdr;
		__le32 memory[4];
		u8 payload[sizeof(struct q6afe_param_v3) + sizeof(struct q6afe_cdc_register)];
	} __packed pkt = {};
	unsigned int bytes;

	if (size > sizeof(struct q6afe_cdc_register))
		return -EINVAL;

	if (instance_id) {
		const struct q6afe_param_v3 param = {
			.module = cpu_to_le32(AFE_MODULE_CDC_DEV_CFG),
			.param = cpu_to_le32(param_id),
			.size = cpu_to_le32(size),
		};

		memcpy(pkt.payload, &param, sizeof(param));
		bytes = sizeof(param);
		pkt.hdr.opcode = AFE_SVC_CMD_SET_PARAM_V2;
		pkt.memory[3] = cpu_to_le32(bytes + size);
	} else {
		const struct q6afe_param_v2 param = {
			.module = cpu_to_le32(AFE_MODULE_CDC_DEV_CFG),
			.param = cpu_to_le32(param_id),
			.size = cpu_to_le16(size),
		};

		memcpy(pkt.payload, &param, sizeof(param));
		bytes = sizeof(param);
		pkt.hdr.opcode = AFE_SVC_CMD_SET_PARAM;
		pkt.memory[0] = cpu_to_le32(bytes + size);
	}
	if (size)
		memcpy(pkt.payload + bytes, data, size);

	pkt.hdr.hdr_field = APR_SEQ_CMD_HDR_FIELD;
	pkt.hdr.pkt_size = offsetof(typeof(pkt), payload) + bytes + size;
	return q6afe_send_sync(afe, NULL, (struct apr_pkt *)&pkt, NULL, NULL);
}

static int q6afe_prepare_mad(struct q6afe_port *port, bool instance_id,
			     const struct q6afe_mad_config *config)
{
	struct q6afe *afe = port->afe;
	const __le32 page[] = { cpu_to_le32(1), cpu_to_le32(1), cpu_to_le32(1) };
	const __le32 slave[] = {
		cpu_to_le32(1),
		cpu_to_le32(lower_32_bits(config->enumeration_address)),
		cpu_to_le32(upper_32_bits(config->enumeration_address)),
		cpu_to_le32(16 << 16),
	};
	const struct {
		__le32 version;
		__le16 device;
		__le16 pgd;
		__le16 interface;
		__le16 bits;
		__le16 format;
		__le16 channels;
		__le16 map[8];
	} __packed slave_port = {
		.version = cpu_to_le32(1),
		.pgd = cpu_to_le16(config->pgd),
		.interface = cpu_to_le16(config->interface),
		.bits = cpu_to_le16(16),
		.channels = cpu_to_le16(1),
		.map = { cpu_to_le16(13) },
	};
	int ret;

	if (port->id != AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_TX || config->mode != 1)
		return -EINVAL;

	for (unsigned int i = 0; i < ARRAY_SIZE(q6afe_tavil_mad_registers); i++) {
		ret = q6afe_mad_service_param(afe, instance_id, AFE_PARAM_ID_CDC_REG_CFG,
					      &q6afe_tavil_mad_registers[i],
					      sizeof(q6afe_tavil_mad_registers[i]));
		if (ret)
			return ret;
	}
	ret = q6afe_mad_service_param(afe, instance_id, AFE_PARAM_ID_CDC_REG_PAGE_CFG,
				      page, sizeof(page));
	if (ret)
		return ret;
	ret = q6afe_mad_service_param(afe, instance_id, AFE_PARAM_ID_CDC_SLIMBUS_SLAVE_CFG,
				      slave, sizeof(slave));
	if (ret)
		return ret;
	ret = q6afe_mad_service_param(afe, instance_id, AFE_PARAM_ID_CDC_REG_CFG_INIT, NULL, 0);
	if (ret)
		return ret;
	ret = q6afe_set_inband_param(afe, NULL, port->id, instance_id, AFE_MODULE_HW_MAD,
				     AFE_PARAM_ID_SLIMBUS_SLAVE_PORT_CFG, &slave_port,
				     sizeof(slave_port));
	if (!ret) {
		port->mad_mode = config->mode;
		port->mad_instance = instance_id;
	}
	return ret;
}

static int q6afe_update_mad(struct q6afe_port *port, bool enable)
{
	const __le32 ctrl[] = {
		cpu_to_le32(1),
		cpu_to_le32(port->mad_mode | (enable ? BIT(16) : 0)),
	};
	int ret;

	guard(mutex)(&port->afe->lock);
	if (!port->mad_mode || port->mad_active == enable)
		return 0;
	ret = q6afe_set_inband_param(port->afe, NULL, port->id, port->mad_instance,
				     AFE_MODULE_HW_MAD, AFE_PARAM_ID_HW_MAD_CTRL,
				     ctrl, sizeof(ctrl));
	if (!ret)
		port->mad_active = enable;
	return ret;
}

int q6afe_prepare_listen(struct q6afe_port *port, u32 acdb_id, u32 rate, bool instance_id,
			 const struct q6afe_mad_config *mad)
{
	struct q6afe *afe = port->afe;
	const struct q6afe_calibration_topology *entry;
	struct q6afe_calibration_slot *cal;
	u32 topology = 0;
	int ret;

	ret = q6core_ensure_legacy_topology();
	if (ret)
		return ret;

	guard(mutex)(&afe->lock);
	list_for_each_entry(entry, &afe->cal_topologies, node) {
		if (!entry->capture || entry->acdb_id != acdb_id)
			continue;
		topology = entry->topology;
		if (!entry->listen)
			break;
	}
	if (topology) {
		const __le32 data[] = { cpu_to_le32(1), cpu_to_le32(topology) };

		ret = q6afe_set_inband_param(afe, NULL, port->id, instance_id,
					     AFE_MODULE_AUDIO_DEV_INTERFACE,
					     AFE_PARAM_ID_SET_TOPOLOGY, data, sizeof(data));
		if (ret)
			return ret;
	}

	list_for_each_entry(cal, &afe->cal_slots, node) {
		struct q6afe_calibration_packet pkt = {};

		if (cal->acdb_id != acdb_id || cal->rate != rate || !cal->size ||
		    (cal->type != Q6AFE_CAL_LSM_TX && cal->type != Q6AFE_CAL_COMMON_TX))
			continue;

		ret = q6afe_map_cal_slot_locked(afe, cal);
		if (ret)
			return ret;
		pkt.hdr.pkt_size = q6afe_calibration_packet(&pkt, port->id,
							    cal->instance_id_supported, cal->size);
		pkt.addr_lo = cpu_to_le32(lower_32_bits(cal->address));
		pkt.addr_hi = cpu_to_le32(upper_32_bits(cal->address));
		pkt.handle = cpu_to_le32(cal->handle);
		ret = q6afe_send_sync(afe, cal->lease, (struct apr_pkt *)&pkt, NULL, NULL);
		if (ret)
			return ret;
		break;
	}
	return mad ? q6afe_prepare_mad(port, instance_id, mad) : 0;
}
EXPORT_SYMBOL_GPL(q6afe_prepare_listen);

#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC)
int q6afe_elliptic_set_param(struct device *dev, bool instance_id_supported,
			    const void *data, size_t size)
{
	struct q6afe *afe = dev_get_drvdata(dev);

	if (!size || size > Q6ELLIPTIC_MAX_COMMAND)
		return -EMSGSIZE;

	guard(mutex)(&afe->lock);
	return q6afe_set_inband_param(afe, NULL, AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_TX,
				     instance_id_supported, Q6ELLIPTIC_MODULE_TX,
				     Q6ELLIPTIC_SET_PARAMS, data, size);
}

int q6afe_elliptic_set_pseudo_port(struct device *dev, bool playback, bool enable)
{
	struct q6afe *afe = dev_get_drvdata(dev);
	struct {
		struct apr_hdr hdr;
		__le16 port_id;
		__le16 timing;
	} __packed cmd = {
		.hdr = {
			.hdr_field = APR_SEQ_CMD_HDR_FIELD,
			.pkt_size = sizeof(cmd),
			.opcode = enable ? AFE_PSEUDOPORT_CMD_START : AFE_PSEUDOPORT_CMD_STOP,
		},
		.port_id = cpu_to_le16(playback ? AFE_PSEUDOPORT_RX_1 : AFE_PSEUDOPORT_TX_1),
		.timing = cpu_to_le16(enable),
	};

	guard(mutex)(&afe->lock);
	return q6afe_send_sync(afe, NULL, (struct apr_pkt *)&cmd, NULL, NULL);
}
#endif

static int q6afe_program_topology(struct q6afe_port *port, struct q6afe_calibration_slot *cal,
				  u32 topology)
{
	const __le32 data[] = { cpu_to_le32(1), cpu_to_le32(topology) };

	return q6afe_set_inband_param(port->afe, NULL, port->id, cal->instance_id_supported,
				      AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_PARAM_ID_SET_TOPOLOGY,
				      data, sizeof(data));
}

/**
 * q6afe_set_quat_vi_feedback() - Select the QUAT MI2S voltage/current feedback
 * @dev: AFE service backing both QUAT DAIs
 * @enable: select the TX port or clear the selection after capture stops
 * @instance_id_supported: firmware supports instance IDs in parameter headers
 *
 * Return: zero after the DSP acknowledges the path, or a negative errno.
 */
int q6afe_set_quat_vi_feedback(struct device *dev, bool enable, bool instance_id_supported)
{
	const struct q6afe_vi_feedback_path path = {
		.minor = cpu_to_le32(1),
		.destination = cpu_to_le32(AFE_PORT_ID_QUATERNARY_MI2S_RX),
		.channels = cpu_to_le32(2),
		.channel_info = { cpu_to_le32(1), cpu_to_le32(2) },
	};
	struct q6afe *afe;
	int ret = -ENODEV;

	/* Unbinding can be waiting for this ALSA control to finish. */
	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver == &qcom_q6afe_driver.driver && device_is_bound(dev)) {
		afe = dev_get_drvdata(dev);
		guard(mutex)(&afe->lock);
		if (enable)
			ret = q6afe_set_inband_param(afe, NULL, AFE_PORT_ID_QUATERNARY_MI2S_TX,
						     instance_id_supported, AFE_MODULE_FEEDBACK,
						     AFE_PARAM_ID_FEEDBACK_PATH_CFG,
						     &path, sizeof(path));
		else
			ret = afe->nxp_tx_started ? -EBUSY : 0;
		if (!ret)
			afe->quat_vi_connected = enable;
	}
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_set_quat_vi_feedback);

struct q6afe_loopback_cfg {
	__le32 minor_version;
	__le16 dst_port_id;
	__le16 routing_mode;
	__le16 enable;
	__le16 reserved;
} __packed;

int q6afe_loopback(struct device *dev, int rx_port_id, int tx_port_id,
		   bool enable, bool instance_id_supported)
{
	int rx_port = q6afe_get_port_id(rx_port_id);
	int tx_port = q6afe_get_port_id(tx_port_id);
	struct q6afe_loopback_cfg cfg;
	struct q6afe *afe;
	int ret = -ENODEV;

	if (!dev || rx_port < 0 || tx_port < 0)
		return -EINVAL;

	cfg = (struct q6afe_loopback_cfg) {
		.minor_version = cpu_to_le32(AFE_API_VERSION_LOOPBACK_CONFIG),
		.dst_port_id = cpu_to_le16(rx_port),
		.routing_mode = cpu_to_le16(AFE_LB_MODE_DEFAULT),
		.enable = cpu_to_le16(enable ? 1 : 0),
	};

	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver == &qcom_q6afe_driver.driver && device_is_bound(dev)) {
		afe = dev_get_drvdata(dev);
		guard(mutex)(&afe->lock);
		ret = q6afe_set_inband_param(afe, NULL, tx_port,
					     instance_id_supported,
					     AFE_MODULE_LOOPBACK,
					     AFE_PARAM_ID_LOOPBACK_CONFIG,
					     &cfg, sizeof(cfg));
	}
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_loopback);

int q6afe_check_quat_rx(struct device *dev, bool receiver)
{
	int ret = -ENODEV;

	if (!dev)
		return -ENODEV;
	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver == &qcom_q6afe_driver.driver && device_is_bound(dev)) {
		struct q6afe *afe = dev_get_drvdata(dev);
		bool ready;

		guard(mutex)(&afe->lock);
		if (receiver)
			ready = afe->quat_rx_state == Q6AFE_QUAT_RX_RECEIVER_STARTED;
		else
			ready = afe->quat_rx_state == Q6AFE_QUAT_RX_SPEAKER_CALIBRATED &&
				afe->quat_vi_connected && afe->nxp_tx_started;
		ret = ready ? 0 : -ENODATA;
	}
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_check_quat_rx);

int q6afe_nxp_speaker_mute(struct device *dev)
{
	const u8 command[32] = { 0x00, 0x81, 0x04, 0x00, 0x00, 0xff, 0x00, 0x00, 0xff };
	int ret = -ENODEV;

	if (!dev)
		return -ENODEV;
	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver == &qcom_q6afe_driver.driver && device_is_bound(dev)) {
		struct q6afe *afe = dev_get_drvdata(dev);
		guard(mutex)(&afe->lock);
		ret = 0;
		if (afe->quat_rx_state == Q6AFE_QUAT_RX_SPEAKER_CALIBRATED) {
			ret = q6afe_set_inband_param(afe, NULL, AFE_PORT_ID_QUATERNARY_MI2S_RX,
						     afe->nxp_rx_instance_id,
						     AFE_MODULE_NXP_SPEAKER_RX,
						     AFE_PARAM_NXP_SPEAKER_COMMAND,
						     command, sizeof(command));
			afe->quat_rx_state = Q6AFE_QUAT_RX_IDLE;
		}
	}
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_nxp_speaker_mute);

int q6afe_set_nxp_speaker_re25(struct q6afe_port *port, bool instance_id_supported,
			       u32 receiver_mohms, u32 speaker_mohms)
{
	struct q6afe *afe = port->afe;
	/* NXP SetRe25C command followed by two 24-bit Q16 coil resistances. */
	u8 command[32] = { 0x00, 0x81, 0x05 };
	int ret;

	if (port->id != AFE_PORT_ID_QUATERNARY_MI2S_RX)
		return -EINVAL;
	if (receiver_mohms <= 4000 || receiver_mohms > U16_MAX ||
	    speaker_mohms <= 4000 || speaker_mohms > U16_MAX)
		return -ENODATA;

	put_unaligned_be24(receiver_mohms * 65536U / 1000, &command[3]);
	put_unaligned_be24(speaker_mohms * 65536U / 1000, &command[6]);

	guard(mutex)(&afe->lock);
	ret = q6afe_set_inband_param(afe, NULL, port->id, instance_id_supported,
				     AFE_MODULE_NXP_SPEAKER_RX, AFE_PARAM_NXP_SPEAKER_COMMAND,
				     command, sizeof(command));
	afe->quat_rx_state = ret ? Q6AFE_QUAT_RX_IDLE : Q6AFE_QUAT_RX_SPEAKER_CALIBRATED;
	afe->nxp_rx_instance_id = instance_id_supported;
	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_set_nxp_speaker_re25);

static int q6afe_apply_hw_delay(struct q6afe_port *port, bool capture, u32 acdb_id,
				u32 rate, u32 fallback_rate, bool instance_id_supported)
{
	struct q6afe *afe = port->afe;
	struct q6afe_calibration_hw_delay *entry;
	const u32 rates[2] = { rate, fallback_rate };
	size_t i, r;

	lockdep_assert_held(&afe->lock);
	for (r = 0; r < ARRAY_SIZE(rates); r++) {
		if (!rates[r] || (r == 1 && rates[1] == rates[0]))
			continue;
		list_for_each_entry(entry, &afe->cal_hw_delays, node) {
			if (entry->capture != capture || entry->acdb_id != acdb_id)
				continue;
			for (i = 0; i < entry->count; i++) {
				if (entry->entries[i].sample_rate != rates[r])
					continue;
				const __le32 data[] = {
					cpu_to_le32(1),
					cpu_to_le32(entry->entries[i].delay_usec),
				};

				return q6afe_set_inband_param(afe, NULL, port->id,
							      instance_id_supported,
							      AFE_MODULE_AUDIO_DEV_INTERFACE,
							      AFE_PARAM_ID_DEVICE_HW_DELAY,
							      data, sizeof(data));
			}
		}
	}
	return 0;
}

/**
 * q6afe_apply_port_calibration() - Configure the matched topology and parameters
 * @port: native AFE port before device start
 * @acdb_id: active route's ACDB device identifier
 * @rate: configured hardware port sample rate
 * @expected_topology: topology required by the route, or zero for any topology
 * @result: topology and protocol installed after acknowledgements
 *
 * Return: zero after the DSP acknowledges the configuration, or a negative errno.
 */
int q6afe_apply_port_calibration(struct q6afe_port *port, u32 acdb_id, u32 rate,
				 u32 expected_topology, struct q6afe_calibration_result *result)
{
	struct q6afe *afe = port->afe;
	bool capture = !q6afe_port_is_playback(port->token);
	enum q6afe_calibration_type type = capture ? Q6AFE_CAL_COMMON_TX : Q6AFE_CAL_COMMON_RX;
	struct q6afe_calibration_topology *entry;
	struct q6afe_calibration_packet packet = {};
	struct q6afe_calibration_slot *iter, *cal = NULL, *fallback = NULL;
	bool receiver, ultrasound_tx, nxp_feedback, empty_cal_ok, quat_mi2s;
	u32 topology = 0;
	size_t length;
	int ret;

	ret = q6core_ensure_legacy_topology();
	if (ret)
		return ret;

	guard(mutex)(&afe->lock);
	if (port->id == AFE_PORT_ID_QUATERNARY_MI2S_RX)
		afe->quat_rx_state = Q6AFE_QUAT_RX_IDLE;
	list_for_each_entry(entry, &afe->cal_topologies, node) {
		if (!entry->listen && entry->capture == capture && entry->acdb_id == acdb_id) {
			topology = entry->topology;
			break;
		}
	}
	if (!topology)
		return -ENODATA;
	if (expected_topology && topology != expected_topology)
		return -EINVAL;
	/* Receiver, ultrasound, and NXP feedback routes may omit parameter payloads. */
	receiver = port->id == AFE_PORT_ID_QUATERNARY_MI2S_RX &&
		   acdb_id == Q6AFE_GUACAMOLE_RECEIVER_ACDB_ID && topology == AFE_TOPOLOGY_DEFAULT_RX;
	ultrasound_tx = port->id == AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_TX &&
			acdb_id == Q6AFE_GUACAMOLE_ULTRASOUND_TX_ACDB_ID &&
			topology == AFE_TOPOLOGY_DEFAULT_TX;
	nxp_feedback = port->id == AFE_PORT_ID_QUATERNARY_MI2S_TX &&
		       topology == Q6AFE_TOPOLOGY_NXP_FEEDBACK;
	empty_cal_ok = receiver || ultrasound_tx || nxp_feedback;
	quat_mi2s = port->id == AFE_PORT_ID_QUATERNARY_MI2S_RX ||
		    port->id == AFE_PORT_ID_QUATERNARY_MI2S_TX;

	list_for_each_entry_reverse(iter, &afe->cal_slots, node) {
		if (iter->type != type || iter->acdb_id != acdb_id ||
		    (!iter->size && !empty_cal_ok))
			continue;
		if (iter->rate == rate) {
			if (!cal || (!cal->size && iter->size))
				cal = iter;
			if (cal->size)
				break;
		} else if (quat_mi2s) {
			if (!fallback || (!fallback->size && iter->size))
				fallback = iter;
		}
	}
	if (!cal)
		cal = fallback;
	if (!cal)
		return -ENODATA;

	ret = q6afe_program_topology(port, cal, topology);
	if (ret)
		return ret;
	ret = q6afe_apply_hw_delay(port, capture, acdb_id, rate, cal->rate,
				   cal->instance_id_supported);
	if (ret)
		return ret;
	if (cal->size) {
		ret = q6afe_map_cal_slot_locked(afe, cal);
		if (ret)
			return ret;
		length = q6afe_calibration_packet(&packet, port->id,
						  cal->instance_id_supported, cal->size);
		packet.hdr.pkt_size = length;
		packet.addr_lo = cpu_to_le32(lower_32_bits(cal->address));
		packet.addr_hi = cpu_to_le32(upper_32_bits(cal->address));
		packet.handle = cpu_to_le32(cal->handle);
		ret = q6afe_send_sync(afe, cal->lease, (struct apr_pkt *)&packet,
				      NULL, NULL);
		if (ret)
			return ret;
	}

	if (port->id == AFE_PORT_ID_QUATERNARY_MI2S_TX)
		afe->nxp_tx_calibrated = topology == Q6AFE_TOPOLOGY_NXP_FEEDBACK;
	if (receiver)
		afe->quat_rx_state = Q6AFE_QUAT_RX_RECEIVER_CONFIGURED;
	result->topology = topology;
	result->instance_id_supported = cal->instance_id_supported;
	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_apply_port_calibration);

static void q6afe_proxy_response(struct q6afe *afe, const struct apr_resp_pkt *data)
{
	struct q6afe_proxy_events *events;
	const u8 *payload = data->payload;
	u32 token = data->hdr.token;
	struct q6afe_port *port;
	int port_index, status;
	u32 opcode;

	if (data->hdr.opcode == AFE_PROXY_STATUS) {
		if (data->payload_size < 4 || get_unaligned_le16(payload + 2) != AFE_PROXY_STATUS_STOP)
			return;
		switch (get_unaligned_le16(payload)) {
		case AFE_PORT_ID_RT_PROXY_RX:
			port_index = AFE_PCM_RX;
			break;
		case AFE_PORT_ID_RT_PROXY_TX:
			port_index = AFE_PCM_TX;
			break;
		default:
			return;
		}
		token = 0;
		status = -EPIPE;
	} else {
		if (data->hdr.opcode != APR_BASIC_RSP_RESULT || data->payload_size < 8)
			return;
		opcode = get_unaligned_le32(payload);
		if (opcode != AFE_PROXY_READ && opcode != AFE_PROXY_WRITE)
			return;
		port_index = opcode == AFE_PROXY_READ ? AFE_PCM_RX : AFE_PCM_TX;
		status = get_unaligned_le32(payload + 4);
		if (status == ADSP_EPENDING)
			return;
		status = status ? -EREMOTEIO : 0;
	}

	port = q6afe_find_port(afe, port_index);
	if (port) {
		scoped_guard(rcu) {
			events = rcu_dereference(port->proxy_events);
			if (events)
				events->notify(events, token, status);
		}
		kref_put(&port->refcount, q6afe_port_free);
	}
}

static int q6afe_callback(struct apr_device *adev, const struct apr_resp_pkt *data)
{
	struct q6afe *afe = dev_get_drvdata(&adev->dev);
	const struct aprv2_ibasic_rsp_result_t *res;
	const struct apr_hdr *hdr = &data->hdr;
	struct q6afe_port *port;
	uint32_t *vote_res;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && hdr->opcode == Q6ELLIPTIC_EVENT) {
		q6elliptic_receive(&adev->dev, data);
		return 0;
	}
	if (hdr->token & AFE_CAL_TOKEN) {
		q6afe_sync_response(afe, data);
		return 0;
	}
	if (hdr->opcode == AFE_PROXY_STATUS || (hdr->token & AFE_PROXY_TOKEN)) {
		q6afe_proxy_response(afe, data);
		return 0;
	}
	if (!data->payload_size)
		return 0;

	switch (hdr->opcode) {
	case APR_BASIC_RSP_RESULT: {
		res = data->payload;
		if (res->status) {
			dev_err(afe->dev, "cmd = 0x%x returned error = 0x%x\n",
				res->opcode, res->status);
		}
		switch (res->opcode) {
		case AFE_PORT_CMD_SET_PARAM_V2:
		case AFE_PORT_CMD_DEVICE_STOP:
		case AFE_PORT_CMD_DEVICE_START:
		case AFE_SVC_CMD_SET_PARAM:
			port = q6afe_find_port(afe, hdr->token);
			if (port) {
				port->result = *res;
				wake_up(&port->wait);
				kref_put(&port->refcount, q6afe_port_free);
			} else if (hdr->token == AFE_CLK_TOKEN) {
				afe->result = *res;
				wake_up(&afe->wait);
			}
			break;
		default:
			dev_err(afe->dev, "Unknown cmd 0x%x\n",	res->opcode);
			break;
		}
	}
		break;
	case AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST:
		vote_res = data->payload;
		afe->result.opcode = hdr->opcode;
		afe->result.status = 0;
		afe->vote_result = *vote_res;
		wake_up(&afe->wait);
		break;
	default:
		break;
	}

	return 0;
}

/**
 * q6afe_get_port_id() - Get port id from a given port index
 *
 * @index: port index
 *
 * Return: Will be an negative on error or valid port_id on success
 */
int q6afe_get_port_id(int index)
{
	if (index < 0 || index >= AFE_PORT_MAX)
		return -EINVAL;

	return port_maps[index].port_id;
}
EXPORT_SYMBOL_GPL(q6afe_get_port_id);

bool q6afe_port_is_playback(unsigned int id)
{
	return id < AFE_PORT_MAX && port_maps[id].is_rx;
}
EXPORT_SYMBOL_GPL(q6afe_port_is_playback);

static int afe_apr_send_pkt(struct q6afe *afe, struct apr_pkt *pkt,
			    struct q6afe_port *port, uint32_t rsp_opcode)
{
	wait_queue_head_t *wait;
	struct aprv2_ibasic_rsp_result_t *result;
	int ret;

	mutex_lock(&afe->lock);
	if (port) {
		wait = &port->wait;
		result = &port->result;
	} else {
		result = &afe->result;
		wait = &afe->wait;
	}

	if (READ_ONCE(afe->offline)) {
		ret = -ENETRESET;
		goto err;
	}

	result->opcode = 0;
	result->status = 0;

	ret = apr_send_pkt(afe->apr, pkt);
	if (ret < 0) {
		dev_err(afe->dev, "packet not transmitted (%d)\n", ret);
		ret = -EINVAL;
		goto err;
	}

	ret = wait_event_timeout(*wait,
				 (result->opcode == rsp_opcode) || READ_ONCE(afe->offline),
				 msecs_to_jiffies(TIMEOUT_MS));
	if (READ_ONCE(afe->offline)) {
		ret = -ENETRESET;
	} else if (!ret) {
		ret = -ETIMEDOUT;
	} else if (result->status > 0) {
		dev_err(afe->dev, "DSP returned error[%x]\n",
			result->status);
		ret = -EINVAL;
	} else {
		ret = 0;
	}

err:
	mutex_unlock(&afe->lock);

	return ret;
}

static int q6afe_set_param(struct q6afe *afe, struct q6afe_port *port,
			   void *data, int param_id, int module_id, int psize,
			   int token)
{
	struct afe_svc_cmd_set_param *param;
	struct afe_port_param_data_v2 *pdata;
	struct apr_pkt *pkt;
	int ret, pkt_size = APR_HDR_SIZE + sizeof(*param) + sizeof(*pdata) + psize;
	u8 stack_buf[128] __aligned(8);
	void *heap_buf __free(kfree) = NULL;
	void *p, *pl;

	if (pkt_size <= sizeof(stack_buf)) {
		memset(stack_buf, 0, pkt_size);
		p = stack_buf;
	} else {
		heap_buf = kzalloc(pkt_size, GFP_KERNEL);
		if (!heap_buf)
			return -ENOMEM;
		p = heap_buf;
	}

	pkt = p;
	param = p + APR_HDR_SIZE;
	pdata = p + APR_HDR_SIZE + sizeof(*param);
	pl = p + APR_HDR_SIZE + sizeof(*param) + sizeof(*pdata);
	memcpy(pl, data, psize);

	pkt->hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					   APR_HDR_LEN(APR_HDR_SIZE),
					   APR_PKT_VER);
	pkt->hdr.pkt_size = pkt_size;
	pkt->hdr.src_port = 0;
	pkt->hdr.dest_port = 0;
	pkt->hdr.token = token;
	pkt->hdr.opcode = AFE_SVC_CMD_SET_PARAM;

	param->payload_size = sizeof(*pdata) + psize;
	param->payload_address_lsw = 0x00;
	param->payload_address_msw = 0x00;
	param->mem_map_handle = 0x00;
	pdata->module_id = module_id;
	pdata->param_id = param_id;
	pdata->param_size = psize;

	ret = afe_apr_send_pkt(afe, pkt, port, AFE_SVC_CMD_SET_PARAM);
	if (ret)
		dev_err(afe->dev, "AFE set params failed %d\n", ret);

	return ret;
}

static int q6afe_port_set_param(struct q6afe_port *port, void *data,
				int param_id, int module_id, int psize)
{
	return q6afe_set_param(port->afe, port, data, param_id, module_id,
			       psize, port->token);
}

static int q6afe_port_set_param_v2(struct q6afe_port *port, const void *data,
				   int param_id, int module_id, int psize)
{
	struct afe_port_cmd_set_param_v2 *param;
	struct afe_port_param_data_v2 *pdata;
	struct q6afe *afe = port->afe;
	struct apr_pkt *pkt;
	u16 port_id = port->id;
	int ret, pkt_size = APR_HDR_SIZE + sizeof(*param) + sizeof(*pdata) + psize;
	u8 stack_buf[128] __aligned(8);
	void *heap_buf __free(kfree) = NULL;
	void *p, *pl;

	if (pkt_size <= sizeof(stack_buf)) {
		memset(stack_buf, 0, pkt_size);
		p = stack_buf;
	} else {
		heap_buf = kzalloc(pkt_size, GFP_KERNEL);
		if (!heap_buf)
			return -ENOMEM;
		p = heap_buf;
	}

	pkt = p;
	param = p + APR_HDR_SIZE;
	pdata = p + APR_HDR_SIZE + sizeof(*param);
	pl = p + APR_HDR_SIZE + sizeof(*param) + sizeof(*pdata);
	memcpy(pl, data, psize);

	pkt->hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					   APR_HDR_LEN(APR_HDR_SIZE),
					   APR_PKT_VER);
	pkt->hdr.pkt_size = pkt_size;
	pkt->hdr.src_port = 0;
	pkt->hdr.dest_port = 0;
	pkt->hdr.token = port->token;
	pkt->hdr.opcode = AFE_PORT_CMD_SET_PARAM_V2;

	param->port_id = port_id;
	param->payload_size = sizeof(*pdata) + psize;
	param->payload_address_lsw = 0x00;
	param->payload_address_msw = 0x00;
	param->mem_map_handle = 0x00;
	pdata->module_id = module_id;
	pdata->param_id = param_id;
	pdata->param_size = psize;

	ret = afe_apr_send_pkt(afe, pkt, port, AFE_PORT_CMD_SET_PARAM_V2);
	if (ret)
		dev_err(afe->dev, "AFE enable for port 0x%x failed %d\n",
		       port_id, ret);

	return ret;
}

static int q6afe_port_set_lpass_clock(struct q6afe_port *port,
				 struct afe_clk_cfg *cfg)
{
	return q6afe_port_set_param_v2(port, cfg,
				       AFE_PARAM_ID_LPAIF_CLK_CONFIG,
				       AFE_MODULE_AUDIO_DEV_INTERFACE,
				       sizeof(*cfg));
}

static int q6afe_set_lpass_clock_v2(struct q6afe_port *port,
				 struct afe_clk_set *cfg)
{
	return q6afe_port_set_param(port, cfg, AFE_PARAM_ID_CLOCK_SET,
				    AFE_MODULE_CLOCK_SET, sizeof(*cfg));
}

static int q6afe_set_digital_codec_core_clock(struct q6afe_port *port,
					      struct afe_digital_clk_cfg *cfg)
{
	return q6afe_port_set_param_v2(port, cfg,
				       AFE_PARAM_ID_INT_DIGITAL_CDC_CLK_CONFIG,
				       AFE_MODULE_AUDIO_DEV_INTERFACE,
				       sizeof(*cfg));
}

int q6afe_set_lpass_clock(struct device *dev, int clk_id, int attri,
			  int clk_root, unsigned int freq)
{
	struct q6afe *afe = dev_get_drvdata(dev->parent);
	struct afe_clk_set cset = {0,};

	cset.clk_set_minor_version = AFE_API_VERSION_CLOCK_SET;
	cset.clk_id = clk_id;
	cset.clk_freq_in_hz = freq;
	cset.clk_attri = attri;
	cset.clk_root = clk_root;
	cset.enable = !!freq;

	return q6afe_set_param(afe, NULL, &cset, AFE_PARAM_ID_CLOCK_SET,
			       AFE_MODULE_CLOCK_SET, sizeof(cset),
			       AFE_CLK_TOKEN);
}
EXPORT_SYMBOL_GPL(q6afe_set_lpass_clock);

int q6afe_port_set_sysclk(struct q6afe_port *port, int clk_id,
			  int clk_src, int clk_root,
			  unsigned int freq, int dir)
{
	struct afe_clk_cfg ccfg = {0,};
	struct afe_clk_set cset = {0,};
	struct afe_digital_clk_cfg dcfg = {0,};
	int ret;

	switch (clk_id) {
	case LPAIF_DIG_CLK:
		dcfg.i2s_cfg_minor_version = AFE_API_VERSION_I2S_CONFIG;
		dcfg.clk_val = freq;
		dcfg.clk_root = clk_root;
		ret = q6afe_set_digital_codec_core_clock(port, &dcfg);
		break;
	case LPAIF_BIT_CLK:
		ccfg.i2s_cfg_minor_version = AFE_API_VERSION_I2S_CONFIG;
		ccfg.clk_val1 = freq;
		ccfg.clk_src = clk_src;
		ccfg.clk_root = clk_root;
		ccfg.clk_set_mode = Q6AFE_LPASS_MODE_CLK1_VALID;
		ret = q6afe_port_set_lpass_clock(port, &ccfg);
		break;

	case LPAIF_OSR_CLK:
		ccfg.i2s_cfg_minor_version = AFE_API_VERSION_I2S_CONFIG;
		ccfg.clk_val2 = freq;
		ccfg.clk_src = clk_src;
		ccfg.clk_root = clk_root;
		ccfg.clk_set_mode = Q6AFE_LPASS_MODE_CLK2_VALID;
		ret = q6afe_port_set_lpass_clock(port, &ccfg);
		break;
	case Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT ... Q6AFE_LPASS_CLK_ID_QUI_MI2S_OSR:
	case Q6AFE_LPASS_CLK_ID_MCLK_1 ... Q6AFE_LPASS_CLK_ID_INT_MCLK_1:
	case Q6AFE_LPASS_CLK_ID_PRI_TDM_IBIT ... Q6AFE_LPASS_CLK_ID_QUIN_TDM_EBIT:
	case Q6AFE_LPASS_CLK_ID_WSA_CORE_MCLK ... Q6AFE_LPASS_CLK_ID_VA_CORE_2X_MCLK:
		cset.clk_set_minor_version = AFE_API_VERSION_CLOCK_SET;
		cset.clk_id = clk_id;
		cset.clk_freq_in_hz = freq;
		cset.clk_attri = clk_src;
		cset.clk_root = clk_root;
		cset.enable = !!freq;
		ret = q6afe_set_lpass_clock_v2(port, &cset);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_port_set_sysclk);

/**
 * q6afe_port_stop() - Stop a afe port
 *
 * @port: Instance of port to stop
 *
 * Return: Will be an negative on packet size on success.
 */
int q6afe_port_stop(struct q6afe_port *port)
{
	struct {
		struct apr_hdr hdr;
		struct afe_port_cmd_device_stop stop;
	} __packed pkt = {};
	struct q6afe *afe = port->afe;
	int port_id = port->id;
	int ret = 0;
	int index;

	if (port->mad_mode) {
		ret = q6afe_update_mad(port, false);
		if (ret)
			return ret;
		port->mad_mode = 0;
	}

	if (port_id == AFE_PORT_ID_QUATERNARY_MI2S_RX ||
	    port_id == AFE_PORT_ID_QUATERNARY_MI2S_TX) {
		guard(mutex)(&afe->lock);
		if (port_id == AFE_PORT_ID_QUATERNARY_MI2S_RX) {
			afe->quat_rx_state = Q6AFE_QUAT_RX_IDLE;
		} else {
			afe->nxp_tx_started = false;
			afe->nxp_tx_calibrated = false;
		}
	}

	index = port->token;
	if (index < 0 || index >= AFE_PORT_MAX) {
		dev_err(afe->dev, "AFE port index[%d] invalid!\n", index);
		return -EINVAL;
	}

	pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					  APR_HDR_LEN(APR_HDR_SIZE),
					  APR_PKT_VER);
	pkt.hdr.pkt_size = sizeof(pkt);
	pkt.hdr.src_port = 0;
	pkt.hdr.dest_port = 0;
	pkt.hdr.token = index;
	pkt.hdr.opcode = AFE_PORT_CMD_DEVICE_STOP;
	pkt.stop.port_id = port_id;
	pkt.stop.reserved = 0;

	ret = afe_apr_send_pkt(afe, (struct apr_pkt *)&pkt, port, AFE_PORT_CMD_DEVICE_STOP);
	if (ret)
		dev_err(afe->dev, "AFE close failed %d\n", ret);

	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_port_stop);

/**
 * q6afe_slim_port_prepare() - Prepare slim afe port.
 *
 * @port: Instance of afe port
 * @cfg: SLIM configuration for the afe port
 *
 */
void q6afe_slim_port_prepare(struct q6afe_port *port,
			     struct q6afe_slim_cfg *cfg)
{
	union afe_port_config *pcfg = &port->port_cfg;

	pcfg->slim_cfg.sb_cfg_minor_version = AFE_API_VERSION_SLIMBUS_CONFIG;
	switch (port->id) {
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_TX:
		pcfg->slim_cfg.slimbus_dev_id = AFE_SLIMBUS_DEVICE_2;
		break;
	default:
		pcfg->slim_cfg.slimbus_dev_id = AFE_SLIMBUS_DEVICE_1;
		break;
	}
	pcfg->slim_cfg.sample_rate = cfg->sample_rate;
	pcfg->slim_cfg.bit_width = cfg->bit_width;
	pcfg->slim_cfg.num_channels = cfg->num_channels;
	pcfg->slim_cfg.data_format = cfg->data_format;
	memcpy(pcfg->slim_cfg.shared_ch_mapping, cfg->ch_mapping,
	       sizeof(pcfg->slim_cfg.shared_ch_mapping));
}
EXPORT_SYMBOL_GPL(q6afe_slim_port_prepare);

/**
 * q6afe_tdm_port_prepare() - Prepare tdm afe port.
 *
 * @port: Instance of afe port
 * @cfg: TDM configuration for the afe port
 *
 */
void q6afe_tdm_port_prepare(struct q6afe_port *port,
			     struct q6afe_tdm_cfg *cfg)
{
	union afe_port_config *pcfg = &port->port_cfg;

	pcfg->tdm_cfg.tdm_cfg_minor_version = AFE_API_VERSION_TDM_CONFIG;
	pcfg->tdm_cfg.num_channels = cfg->num_channels;
	pcfg->tdm_cfg.sample_rate = cfg->sample_rate;
	pcfg->tdm_cfg.bit_width = cfg->bit_width;
	pcfg->tdm_cfg.data_format = cfg->data_format;
	pcfg->tdm_cfg.sync_mode = cfg->sync_mode;
	pcfg->tdm_cfg.sync_src = cfg->sync_src;
	pcfg->tdm_cfg.nslots_per_frame = cfg->nslots_per_frame;

	pcfg->tdm_cfg.slot_width = cfg->slot_width;
	pcfg->tdm_cfg.slot_mask = cfg->slot_mask;
	port->scfg = kzalloc_obj(*port->scfg);
	if (!port->scfg)
		return;

	port->scfg->minor_version = AFE_API_VERSION_SLOT_MAPPING_CONFIG;
	port->scfg->num_channels = cfg->num_channels;
	port->scfg->bitwidth = cfg->bit_width;
	port->scfg->data_align_type = cfg->data_align_type;
	memcpy(port->scfg->ch_mapping, cfg->ch_mapping,
			sizeof(u16) * AFE_PORT_MAX_AUDIO_CHAN_CNT);
}
EXPORT_SYMBOL_GPL(q6afe_tdm_port_prepare);

/**
 * afe_port_send_usb_dev_param() - Send USB dev token
 *
 * @port: Instance of afe port
 * @token: USB card, PCM device and stream direction
 * @endian: byte order of the USB endpoint
 * @service_interval: requested USB service interval in microseconds
 *
 * The USB dev token carries information about which USB SND card instance and
 * PCM device to execute the offload on.  This information is carried through
 * to the stream enable QMI request, which is handled by the offload class
 * driver.  The information is parsed to determine which USB device to query
 * the required resources for.
 */
int afe_port_send_usb_dev_param(struct q6afe_port *port, u32 token,
			       u32 endian, u32 service_interval)
{
	struct afe_param_id_usb_audio_dev_params usb_dev;
	int ret;

	memset(&usb_dev, 0, sizeof(usb_dev));

	usb_dev.cfg_minor_version = AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG;
	usb_dev.dev_token = token;
	ret = q6afe_port_set_param_v2(port, &usb_dev,
				      AFE_PARAM_ID_USB_AUDIO_DEV_PARAMS,
				      AFE_MODULE_AUDIO_DEV_INTERFACE,
				      sizeof(usb_dev));
	if (ret) {
		dev_err(port->afe->dev, "%s: AFE device param cmd failed %d\n",
			__func__, ret);
		return ret;
	}

	port->port_cfg.usb_cfg.endian = endian;
	port->port_cfg.usb_cfg.service_interval = service_interval;
	return 0;
}
EXPORT_SYMBOL_GPL(afe_port_send_usb_dev_param);

static int afe_port_send_usb_params(struct q6afe_port *port)
{
	union afe_port_config *pcfg = &port->port_cfg;
	struct afe_param_id_usb_audio_dev_lpcm_fmt lpcm_fmt;
	struct afe_param_id_usb_audio_svc_interval svc_int;
	int ret;

	memset(&lpcm_fmt, 0, sizeof(lpcm_fmt));
	memset(&svc_int, 0, sizeof(svc_int));

	lpcm_fmt.cfg_minor_version = AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG;
	lpcm_fmt.endian = pcfg->usb_cfg.endian;
	ret = q6afe_port_set_param_v2(port, &lpcm_fmt,
				      AFE_PARAM_ID_USB_AUDIO_DEV_LPCM_FMT,
				      AFE_MODULE_AUDIO_DEV_INTERFACE, sizeof(lpcm_fmt));
	if (ret) {
		dev_err(port->afe->dev, "%s: AFE device param cmd LPCM_FMT failed %d\n",
			__func__, ret);
		return ret;
	}

	svc_int.cfg_minor_version = AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG;
	svc_int.svc_interval = pcfg->usb_cfg.service_interval;
	ret = q6afe_port_set_param_v2(port, &svc_int,
				      AFE_PARAM_ID_USB_AUDIO_SVC_INTERVAL,
				      AFE_MODULE_AUDIO_DEV_INTERFACE, sizeof(svc_int));
	if (ret)
		dev_err(port->afe->dev, "%s: AFE device param cmd svc_interval failed %d\n",
			__func__, ret);

	return ret;
}

/**
 * q6afe_usb_port_prepare() - Prepare usb afe port.
 *
 * @port: Instance of afe port
 * @cfg: USB configuration for the afe port
 *
 */
int q6afe_usb_port_prepare(struct q6afe_port *port,
			   const struct q6afe_usb_cfg *cfg)
{
	union afe_port_config *pcfg = &port->port_cfg;

	pcfg->usb_cfg.cfg_minor_version = AFE_API_MINOR_VERSION_USB_AUDIO_CONFIG;
	pcfg->usb_cfg.sample_rate = cfg->sample_rate;
	pcfg->usb_cfg.num_channels = cfg->num_channels;
	pcfg->usb_cfg.bit_width = cfg->bit_width;

	return afe_port_send_usb_params(port);
}
EXPORT_SYMBOL_GPL(q6afe_usb_port_prepare);

/**
 * q6afe_hdmi_port_prepare() - Prepare hdmi afe port.
 *
 * @port: Instance of afe port
 * @cfg: HDMI configuration for the afe port
 *
 */
void q6afe_hdmi_port_prepare(struct q6afe_port *port,
			     struct q6afe_hdmi_cfg *cfg)
{
	union afe_port_config *pcfg = &port->port_cfg;

	pcfg->hdmi_multi_ch.hdmi_cfg_minor_version =
					AFE_API_VERSION_HDMI_CONFIG;
	pcfg->hdmi_multi_ch.datatype = cfg->datatype;
	pcfg->hdmi_multi_ch.channel_allocation = cfg->channel_allocation;
	pcfg->hdmi_multi_ch.sample_rate = cfg->sample_rate;
	pcfg->hdmi_multi_ch.bit_width = cfg->bit_width;
}
EXPORT_SYMBOL_GPL(q6afe_hdmi_port_prepare);

/**
 * q6afe_i2s_port_prepare() - Prepare i2s afe port.
 *
 * @port: Instance of afe port
 * @cfg: I2S configuration for the afe port
 * Return: Will be an negative on error and zero on success.
 */
int q6afe_i2s_port_prepare(struct q6afe_port *port, struct q6afe_i2s_cfg *cfg)
{
	union afe_port_config *pcfg = &port->port_cfg;
	struct device *dev = port->afe->dev;
	int num_sd_lines;

	pcfg->i2s_cfg.i2s_cfg_minor_version = AFE_API_VERSION_I2S_CONFIG;
	pcfg->i2s_cfg.sample_rate = cfg->sample_rate;
	pcfg->i2s_cfg.bit_width = cfg->bit_width;
	pcfg->i2s_cfg.data_format = AFE_LINEAR_PCM_DATA;

	switch (cfg->fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
		pcfg->i2s_cfg.ws_src = AFE_PORT_CONFIG_I2S_WS_SRC_INTERNAL;
		break;
	case SND_SOC_DAIFMT_BC_FC:
		/* CPU is slave */
		pcfg->i2s_cfg.ws_src = AFE_PORT_CONFIG_I2S_WS_SRC_EXTERNAL;
		break;
	default:
		break;
	}

	num_sd_lines = hweight_long(cfg->sd_line_mask);

	switch (num_sd_lines) {
	case 0:
		dev_err(dev, "no line is assigned\n");
		return -EINVAL;
	case 1:
		switch (cfg->sd_line_mask) {
		case AFE_PORT_I2S_SD0_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_SD0;
			break;
		case AFE_PORT_I2S_SD1_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_SD1;
			break;
		case AFE_PORT_I2S_SD2_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_SD2;
			break;
		case AFE_PORT_I2S_SD3_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_SD3;
			break;
		default:
			dev_err(dev, "Invalid SD lines\n");
			return -EINVAL;
		}
		break;
	case 2:
		switch (cfg->sd_line_mask) {
		case AFE_PORT_I2S_SD0_1_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_QUAD01;
			break;
		case AFE_PORT_I2S_SD2_3_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_QUAD23;
			break;
		default:
			dev_err(dev, "Invalid SD lines\n");
			return -EINVAL;
		}
		break;
	case 3:
		switch (cfg->sd_line_mask) {
		case AFE_PORT_I2S_SD0_1_2_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_6CHS;
			break;
		default:
			dev_err(dev, "Invalid SD lines\n");
			return -EINVAL;
		}
		break;
	case 4:
		switch (cfg->sd_line_mask) {
		case AFE_PORT_I2S_SD0_1_2_3_MASK:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_8CHS;

			break;
		default:
			dev_err(dev, "Invalid SD lines\n");
			return -EINVAL;
		}
		break;
	default:
		dev_err(dev, "Invalid SD lines\n");
		return -EINVAL;
	}

	switch (cfg->num_channels) {
	case 1:
	case 2:
		switch (pcfg->i2s_cfg.channel_mode) {
		case AFE_PORT_I2S_QUAD01:
		case AFE_PORT_I2S_6CHS:
		case AFE_PORT_I2S_8CHS:
			pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_SD0;
			break;
		case AFE_PORT_I2S_QUAD23:
				pcfg->i2s_cfg.channel_mode = AFE_PORT_I2S_SD2;
			break;
		}

		if (cfg->num_channels == 2)
			pcfg->i2s_cfg.mono_stereo = AFE_PORT_I2S_STEREO;
		else
			pcfg->i2s_cfg.mono_stereo = AFE_PORT_I2S_MONO;

		break;
	case 3:
	case 4:
		if (pcfg->i2s_cfg.channel_mode < AFE_PORT_I2S_QUAD01) {
			dev_err(dev, "Invalid Channel mode\n");
			return -EINVAL;
		}
		break;
	case 5:
	case 6:
		if (pcfg->i2s_cfg.channel_mode < AFE_PORT_I2S_6CHS) {
			dev_err(dev, "Invalid Channel mode\n");
			return -EINVAL;
		}
		break;
	case 7:
	case 8:
		if (pcfg->i2s_cfg.channel_mode < AFE_PORT_I2S_8CHS) {
			dev_err(dev, "Invalid Channel mode\n");
			return -EINVAL;
		}
		break;
	default:
		break;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(q6afe_i2s_port_prepare);

/**
 * q6afe_cdc_dma_port_prepare() - Prepare dma afe port.
 *
 * @port: Instance of afe port
 * @cfg: DMA configuration for the afe port
 *
 */
void q6afe_cdc_dma_port_prepare(struct q6afe_port *port,
				struct q6afe_cdc_dma_cfg *cfg)
{
	union afe_port_config *pcfg = &port->port_cfg;
	struct afe_param_id_cdc_dma_cfg *dma_cfg = &pcfg->dma_cfg;

	dma_cfg->cdc_dma_cfg_minor_version = AFE_API_VERSION_CODEC_DMA_CONFIG;
	dma_cfg->sample_rate = cfg->sample_rate;
	dma_cfg->bit_width = cfg->bit_width;
	dma_cfg->data_format = cfg->data_format;
	dma_cfg->num_channels = cfg->num_channels;
	if (!cfg->active_channels_mask)
		dma_cfg->active_channels_mask = (1 << cfg->num_channels) - 1;
}
EXPORT_SYMBOL_GPL(q6afe_cdc_dma_port_prepare);

static int q6afe_a2dp_set_u32(struct q6afe_port *port, u32 module, u32 param, u32 value)
{
	__le32 data = cpu_to_le32(value);

	return q6afe_port_set_param_v2(port, &data, param, module, sizeof(data));
}

int q6afe_a2dp_set_tws_mode(struct q6afe_port *port, u32 mode)
{
	return q6afe_a2dp_set_u32(port, AFE_MODULE_ID_ENCODER, AFE_ENCODER_PARAM_APTX_MONO, mode);
}
EXPORT_SYMBOL_GPL(q6afe_a2dp_set_tws_mode);

static int q6afe_a2dp_encoder_config(struct q6afe_port *port,
				     const struct q6afe_a2dp_config *config)
{
	const union q6afe_a2dp_encoder *encoder = &config->encoder;
	const struct q6afe_a2dp_abr *abr = NULL;
	const u32 module = AFE_MODULE_ID_ENCODER;
	struct {
		__le32 size;
		union q6afe_a2dp_encoder data;
	} block = {};
	size_t size = sizeof(block.data);
	int ret;

	static_assert(sizeof(block.data) == 124);
	static_assert(sizeof(encoder->ldac.abr) == 61);
	static_assert(sizeof(encoder->aptx_adaptive) == 121);
	ret = q6afe_a2dp_set_u32(port, module, AFE_ENCODER_PARAM_FORMAT, config->format);
	if (ret)
		return ret;

	if (config->format == Q6AFE_A2DP_LDAC) {
		size -= sizeof(encoder->ldac.abr);
		if (encoder->ldac.abr.enabled)
			abr = &encoder->ldac.abr;
	} else if (config->format == Q6AFE_A2DP_AAC) {
		size -= sizeof(encoder->aac.frame);
	}

	block.size = cpu_to_le32(size);
	memcpy(&block.data, encoder, size);
	ret = q6afe_port_set_param_v2(port, &block, AFE_ENCODER_PARAM_CONFIG, module,
				      sizeof(block.size) + size);
	if (ret)
		return ret;

	switch (config->format) {
	case Q6AFE_A2DP_AAC:
		if (le32_to_cpu(encoder->aac.frame.value))
			ret = q6afe_port_set_param_v2(port, &encoder->aac.frame,
						      AFE_ENCODER_PARAM_AAC_FRAME_SIZE, module,
						      sizeof(encoder->aac.frame));
		break;
	case Q6AFE_A2DP_APTX:
		ret = q6afe_a2dp_set_u32(port, module, AFE_ENCODER_PARAM_APTX_SYNC,
					le32_to_cpu(encoder->aptx.sync_mode));
		break;
	case Q6AFE_A2DP_APTX_ADAPTIVE:
		ret = q6afe_port_set_param_v2(port, &encoder->aptx_adaptive.init,
					      AFE_ENCODER_PARAM_APTX_INIT, module,
					      sizeof(encoder->aptx_adaptive.init));
		abr = &encoder->aptx_adaptive.abr;
		break;
	default:
		break;
	}

	if (ret)
		return ret;
	ret = q6afe_a2dp_set_u32(port, module, AFE_ENCODER_PARAM_PACKETIZER,
				AFE_MODULE_ID_PACKETIZER_COP);
	if (ret)
		return ret;
	ret = q6afe_a2dp_set_u32(port, module, AFE_ENCODER_PARAM_SCRAMBLING, config->scrambler);
	if (ret)
		return ret;

	if (config->format == Q6AFE_A2DP_APTX) {
		ret = q6afe_a2dp_set_tws_mode(port, config->channel_mode);
		if (ret)
			return ret;
	}
	if (!abr)
		return 0;
	ret = q6afe_port_set_param_v2(port, abr, AFE_ENCODER_PARAM_BITRATE_MAP, module,
				      offsetof(struct q6afe_a2dp_abr, imc));
	if (ret)
		return ret;

	return q6afe_port_set_param_v2(port, &abr->imc, AFE_ENCDEC_PARAM_IMC, module,
				       sizeof(abr->imc));
}

static int q6afe_a2dp_configure(struct q6afe_port *port, const struct q6afe_a2dp_config *config)
{
	const struct afe_param_id_slimbus_cfg *slim = &port->port_cfg.slim_cfg;
	struct {
		__le32 version;
		__le32 rate;
		__le16 width;
		__le16 channels;
		__le16 format;
		__le16 reserved;
	} media = {
		.version = cpu_to_le32(1),
		.rate = cpu_to_le32(slim->sample_rate),
		.width = cpu_to_le16(config->bit_width ?: slim->bit_width),
		.channels = cpu_to_le16(config->channels ?: slim->num_channels),
	};
	int ret;

	if (port->id == AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_RX) {
		ret = q6afe_a2dp_encoder_config(port, config);
		if (config->format == Q6AFE_A2DP_LDAC)
			media.rate = config->encoder.ldac.custom.rate;
		else if (config->format == Q6AFE_A2DP_APTX_ADAPTIVE)
			media.rate = config->encoder.aptx_adaptive.custom.rate;
	} else {
		u32 depacketizer = config->format == Q6AFE_A2DP_LDAC_FEEDBACK ?
			AFE_MODULE_ID_DEPACKETIZER_COP : AFE_MODULE_ID_DEPACKETIZER_V1;

		ret = q6afe_a2dp_set_u32(port, AFE_MODULE_ID_DECODER,
					AFE_DECODER_PARAM_DEPACKETIZER, depacketizer);
		if (ret)
			return ret;
		ret = q6afe_port_set_param_v2(port, &config->feedback, AFE_ENCDEC_PARAM_IMC,
					      AFE_MODULE_ID_DECODER, sizeof(config->feedback));
	}
	if (ret)
		return ret;

	return q6afe_port_set_param_v2(port, &media, AFE_PARAM_ID_PORT_MEDIA_TYPE,
				       AFE_MODULE_PORT, sizeof(media));
}

void q6afe_record_port_prepare(struct q6afe_port *port, unsigned int rate,
			       unsigned int channels)
{
	port->port_cfg.pseudo_cfg = (struct q6afe_pseudo_config) {
		.version = cpu_to_le32(1),
		.bit_width = cpu_to_le16(16),
		.channels = cpu_to_le16(channels),
		.timing = cpu_to_le16(1), /* Real-time timer. */
		.rate = cpu_to_le32(rate),
	};
}
EXPORT_SYMBOL_GPL(q6afe_record_port_prepare);

/**
 * q6afe_port_start() - Start an AFE port
 *
 * @port: Instance of port to start
 * @a2dp: Optional SLIM7 encoder or feedback configuration
 *
 * Return: Zero on success or a negative errno.
 */
int q6afe_port_start(struct q6afe_port *port, const struct q6afe_a2dp_config *a2dp)
{
	struct {
		struct apr_hdr hdr;
		struct afe_port_cmd_device_start start;
	} __packed start_pkt = {};
	struct q6afe *afe = port->afe;
	union afe_port_config config = port->port_cfg;
	int port_id = port->id;
	int ret, param_id = port->cfg_type;
	size_t cfg_size = sizeof(config);

	if (param_id == AFE_PARAM_ID_RT_PROXY_CONFIG)
		cfg_size = sizeof(config.proxy_cfg);
	else if (param_id == AFE_PARAM_ID_PSEUDO_PORT_CONFIG)
		cfg_size = sizeof(config.pseudo_cfg);

	if (a2dp)
		config.slim_cfg.data_format = AFE_SB_FORMAT_COMPRESSED;
	ret = q6afe_port_set_param_v2(port, &config, param_id,
				      AFE_MODULE_AUDIO_DEV_INTERFACE, cfg_size);
	if (ret) {
		dev_err(afe->dev, "AFE enable for port 0x%x failed %d\n",
			port_id, ret);
		return ret;
	}

	if (a2dp) {
		ret = q6afe_a2dp_configure(port, a2dp);
		if (ret)
			return ret;
	}

	if (port->scfg) {
		ret  = q6afe_port_set_param_v2(port, port->scfg,
					AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG,
					AFE_MODULE_TDM, sizeof(*port->scfg));
		if (ret) {
			dev_err(afe->dev, "AFE enable for port 0x%x failed %d\n",
			port_id, ret);
			return ret;
		}
	}

	start_pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
						APR_HDR_LEN(APR_HDR_SIZE),
						APR_PKT_VER);
	start_pkt.hdr.pkt_size = sizeof(start_pkt);
	start_pkt.hdr.src_port = 0;
	start_pkt.hdr.dest_port = 0;
	start_pkt.hdr.token = port->token;
	start_pkt.hdr.opcode = AFE_PORT_CMD_DEVICE_START;
	start_pkt.start.port_id = port_id;

	if (port->mad_mode) {
		ret = q6afe_update_mad(port, true);
		if (ret)
			return ret;
	}
	ret = afe_apr_send_pkt(afe, (struct apr_pkt *)&start_pkt, port,
			       AFE_PORT_CMD_DEVICE_START);
	if (ret) {
		if (port->mad_mode)
			q6afe_update_mad(port, false);
		dev_err(afe->dev, "AFE enable for port 0x%x failed %d\n",
			port_id, ret);
	} else if (port_id == AFE_PORT_ID_QUATERNARY_MI2S_TX) {
		guard(mutex)(&afe->lock);
		afe->nxp_tx_started = afe->nxp_tx_calibrated && afe->quat_vi_connected;
	} else if (port_id == AFE_PORT_ID_QUATERNARY_MI2S_RX) {
		guard(mutex)(&afe->lock);
		if (afe->quat_rx_state == Q6AFE_QUAT_RX_RECEIVER_CONFIGURED)
			afe->quat_rx_state = Q6AFE_QUAT_RX_RECEIVER_STARTED;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6afe_port_start);

/**
 * q6afe_port_get_from_id() - Get port instance from a port id
 *
 * @dev: Pointer to afe child device.
 * @id: port id
 *
 * Return: Will be an error pointer on error or a valid afe port
 * on success.
 */
struct q6afe_port *q6afe_port_get_from_id(struct device *dev, int id)
{
	int port_id;
	struct q6afe *afe = dev_get_drvdata(dev->parent);
	struct q6afe_port *port;
	int cfg_type;

	if (id < 0 || id >= AFE_PORT_MAX) {
		dev_err(dev, "AFE port token[%d] invalid!\n", id);
		return ERR_PTR(-EINVAL);
	}

	/* if port is multiple times bind/unbind before callback finishes */
	port = q6afe_find_port(afe, id);
	if (port) {
		dev_err(dev, "AFE Port already open\n");
		return port;
	}

	port_id = port_maps[id].port_id;

	switch (port_id) {
	case AFE_PORT_ID_MULTICHAN_HDMI_RX:
	case AFE_PORT_ID_HDMI_OVER_DP_RX:
		cfg_type = AFE_PARAM_ID_HDMI_CONFIG;
		break;
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_0_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_1_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_3_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_4_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_6_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_0_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_1_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_2_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_3_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_4_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_5_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_6_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_7_TX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_8_RX:
	case AFE_PORT_ID_SLIMBUS_MULTI_CHAN_8_TX:
		cfg_type = AFE_PARAM_ID_SLIMBUS_CONFIG;
		break;

	case AFE_PORT_ID_PRIMARY_MI2S_RX:
	case AFE_PORT_ID_PRIMARY_MI2S_TX:
	case AFE_PORT_ID_SECONDARY_MI2S_RX:
	case AFE_PORT_ID_SECONDARY_MI2S_TX:
	case AFE_PORT_ID_TERTIARY_MI2S_RX:
	case AFE_PORT_ID_TERTIARY_MI2S_TX:
	case AFE_PORT_ID_QUATERNARY_MI2S_RX:
	case AFE_PORT_ID_QUATERNARY_MI2S_TX:
	case AFE_PORT_ID_QUINARY_MI2S_RX:
	case AFE_PORT_ID_QUINARY_MI2S_TX:
	case AFE_PORT_ID_SENARY_MI2S_RX:
	case AFE_PORT_ID_SENARY_MI2S_TX:
	case AFE_PORT_ID_INT0_MI2S_RX:
	case AFE_PORT_ID_INT0_MI2S_TX:
	case AFE_PORT_ID_INT1_MI2S_RX:
	case AFE_PORT_ID_INT1_MI2S_TX:
	case AFE_PORT_ID_INT2_MI2S_RX:
	case AFE_PORT_ID_INT2_MI2S_TX:
	case AFE_PORT_ID_INT3_MI2S_RX:
	case AFE_PORT_ID_INT3_MI2S_TX:
	case AFE_PORT_ID_INT4_MI2S_RX:
	case AFE_PORT_ID_INT4_MI2S_TX:
	case AFE_PORT_ID_INT5_MI2S_RX:
	case AFE_PORT_ID_INT5_MI2S_TX:
	case AFE_PORT_ID_INT6_MI2S_RX:
	case AFE_PORT_ID_INT6_MI2S_TX:
		cfg_type = AFE_PARAM_ID_I2S_CONFIG;
		break;
	case AFE_PORT_ID_PRIMARY_TDM_RX ... AFE_PORT_ID_QUINARY_TDM_TX_7:
		cfg_type = AFE_PARAM_ID_TDM_CONFIG;
		break;
	case AFE_PORT_ID_WSA_CODEC_DMA_RX_0 ... AFE_PORT_ID_RX_CODEC_DMA_RX_7:
		cfg_type = AFE_PARAM_ID_CODEC_DMA_CONFIG;
		break;
	case AFE_PORT_ID_USB_RX:
	case AFE_PORT_ID_USB_TX:
		cfg_type = AFE_PARAM_ID_USB_AUDIO_CONFIG;
		break;
	case AFE_PORT_ID_RT_PROXY_RX:
	case AFE_PORT_ID_RT_PROXY_TX:
		cfg_type = AFE_PARAM_ID_RT_PROXY_CONFIG;
		break;
	case AFE_PORT_ID_VOICE_RECORD_RX:
	case AFE_PORT_ID_VOICE_RECORD_TX:
	case AFE_PORT_ID_VOICE_PLAYBACK_TX:
	case AFE_PORT_ID_VOICE2_PLAYBACK_TX:
		cfg_type = AFE_PARAM_ID_PSEUDO_PORT_CONFIG;
		break;
	default:
		dev_err(dev, "Invalid port id 0x%x\n", port_id);
		return ERR_PTR(-EINVAL);
	}

	port = kzalloc_obj(*port, GFP_KERNEL);
	if (!port)
		return ERR_PTR(-ENOMEM);

	init_waitqueue_head(&port->wait);

	port->token = id;
	port->id = port_id;
	port->afe = afe;
	port->cfg_type = cfg_type;
	kref_init(&port->refcount);

	scoped_guard(spinlock_irqsave, &afe->port_list_lock)
		list_add_tail(&port->node, &afe->port_list);

	return port;

}
EXPORT_SYMBOL_GPL(q6afe_port_get_from_id);

/**
 * q6afe_port_put() - Release port reference
 *
 * @port: Instance of port to put
 */
void q6afe_port_put(struct q6afe_port *port)
{
	kref_put(&port->refcount, q6afe_port_free);
}
EXPORT_SYMBOL_GPL(q6afe_port_put);

int q6afe_unvote_lpass_core_hw(struct device *dev, uint32_t hw_block_id,
			       uint32_t client_handle)
{
	struct q6afe *afe = dev_get_drvdata(dev->parent);
	struct {
		struct apr_hdr hdr;
		struct afe_cmd_remote_lpass_core_hw_devote_request vote_cfg;
	} __packed pkt = {};
	int ret;

	pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					  APR_HDR_LEN(APR_HDR_SIZE),
					  APR_PKT_VER);
	pkt.hdr.pkt_size = sizeof(pkt);
	pkt.hdr.src_port = 0;
	pkt.hdr.dest_port = 0;
	pkt.hdr.token = hw_block_id;
	pkt.hdr.opcode = AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST;
	pkt.vote_cfg.hw_block_id = hw_block_id;
	pkt.vote_cfg.client_handle = client_handle;

	ret = apr_send_pkt(afe->apr, (struct apr_pkt *)&pkt);
	if (ret < 0)
		dev_err(afe->dev, "AFE failed to unvote (%d)\n", hw_block_id);

	return ret;
}
EXPORT_SYMBOL(q6afe_unvote_lpass_core_hw);

int q6afe_vote_lpass_core_hw(struct device *dev, uint32_t hw_block_id,
			     const char *client_name, uint32_t *client_handle)
{
	struct q6afe *afe = dev_get_drvdata(dev->parent);
	struct {
		struct apr_hdr hdr;
		struct afe_cmd_remote_lpass_core_hw_vote_request vote_cfg;
	} __packed pkt = {};
	int ret;

	pkt.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					  APR_HDR_LEN(APR_HDR_SIZE),
					  APR_PKT_VER);
	pkt.hdr.pkt_size = sizeof(pkt);
	pkt.hdr.src_port = 0;
	pkt.hdr.dest_port = 0;
	pkt.hdr.token = hw_block_id;
	pkt.hdr.opcode = AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST;
	pkt.vote_cfg.hw_block_id = hw_block_id;
	strscpy(pkt.vote_cfg.client_name, client_name,
		sizeof(pkt.vote_cfg.client_name));

	ret = afe_apr_send_pkt(afe, (struct apr_pkt *)&pkt, NULL,
			       AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST);
	if (ret)
		dev_err(afe->dev, "AFE failed to vote (%d)\n", hw_block_id);
	else
		*client_handle = afe->vote_result;

	return ret;
}
EXPORT_SYMBOL(q6afe_vote_lpass_core_hw);

static int q6afe_probe(struct apr_device *adev)
{
	struct q6afe *afe;
	struct device *dev = &adev->dev;
	int ret;

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	if (!afe)
		return -ENOMEM;

	q6core_get_svc_api_info(adev->svc_id, &afe->ainfo);
	afe->apr = adev;
	mutex_init(&afe->lock);
	init_waitqueue_head(&afe->wait);
	afe->dev = dev;
	INIT_LIST_HEAD(&afe->cal_slots);
	INIT_LIST_HEAD(&afe->cal_topologies);
	INIT_LIST_HEAD(&afe->cal_hw_delays);
	init_completion(&afe->cal_reply.done);
	spin_lock_init(&afe->cal_lock);
	if (of_property_present(dev->of_node, "qcom,dma-device")) {
		afe->dma_dev = q6dsp_dma_get_device(dev);
		if (IS_ERR(afe->dma_dev))
			return dev_err_probe(dev, PTR_ERR(afe->dma_dev),
					     "failed to get audio DMA device\n");
	}
	INIT_LIST_HEAD(&afe->port_list);
	spin_lock_init(&afe->port_list_lock);

	dev_set_drvdata(dev, afe);

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && oneplus_sm8150_machine())
		q6elliptic_attach(dev);
	ret = devm_of_platform_populate(dev);
	if (ret && IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && oneplus_sm8150_machine())
		q6elliptic_detach(dev);
	return ret;
}

static void q6afe_ssr_down(struct apr_device *adev)
{
	struct q6afe *afe = dev_get_drvdata(&adev->dev);
	struct q6afe_calibration_slot *cal;
	struct q6afe_port *port;

	WRITE_ONCE(afe->offline, true);
	wake_up_all(&afe->wait);
	scoped_guard(spinlock_irqsave, &afe->port_list_lock) {
		list_for_each_entry(port, &afe->port_list, node)
			wake_up_all(&port->wait);
	}
	scoped_guard(spinlock_irqsave, &afe->cal_lock) {
		if (afe->cal_reply.token) {
			afe->cal_reply.status = -ENETRESET;
			complete_all(&afe->cal_reply.done);
		}
	}
	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC))
		q6elliptic_ssr_down(&adev->dev);

	guard(mutex)(&afe->lock);
	afe->quat_vi_connected = false;
	afe->nxp_tx_calibrated = false;
	afe->nxp_tx_started = false;
	afe->quat_rx_state = Q6AFE_QUAT_RX_IDLE;
	list_for_each_entry(cal, &afe->cal_slots, node) {
		if (cal->lease) {
			q6dsp_dma_release_buffer(cal->lease, true);
			cal->lease = NULL;
			cal->handle = 0;
		}
	}
}

static void q6afe_ssr_up(struct apr_device *adev)
{
	struct q6afe *afe = dev_get_drvdata(&adev->dev);

	scoped_guard(mutex, &afe->lock) {
		WRITE_ONCE(afe->offline, false);
		q6core_get_svc_api_info(adev->svc_id, &afe->ainfo);
	}
	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC))
		q6elliptic_ssr_up(&adev->dev);
}

static void q6afe_remove(struct apr_device *adev)
{
	struct q6afe *afe = dev_get_drvdata(&adev->dev);
	struct q6afe_calibration_slot *cal, *next;
	struct q6afe_calibration_topology *entry, *tmp;
	struct q6afe_calibration_hw_delay *delay, *delay_tmp;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC))
		q6elliptic_detach(&adev->dev);
	guard(mutex)(&afe->lock);
	list_for_each_entry_safe(cal, next, &afe->cal_slots, node) {
		if (cal->lease)
			q6dsp_dma_release_buffer(cal->lease, true);
		if (cal->dmabuf)
			dma_buf_put(cal->dmabuf);
		list_del(&cal->node);
		kfree(cal);
	}
	list_for_each_entry_safe(entry, tmp, &afe->cal_topologies, node) {
		list_del(&entry->node);
		kfree(entry);
	}
	list_for_each_entry_safe(delay, delay_tmp, &afe->cal_hw_delays, node) {
		list_del(&delay->node);
		kfree(delay->entries);
		kfree(delay);
	}
}

#ifdef CONFIG_OF
static const struct of_device_id q6afe_device_id[2] = {
	{ .compatible = "qcom,q6afe" },
};
MODULE_DEVICE_TABLE(of, q6afe_device_id);
#endif

static struct apr_driver qcom_q6afe_driver = {
	.probe = q6afe_probe,
	.remove = q6afe_remove,
	.ssr_down = q6afe_ssr_down,
	.ssr_up = q6afe_ssr_up,
	.callback = q6afe_callback,
	.driver = {
		.name = "qcom-q6afe",
		.of_match_table = of_match_ptr(q6afe_device_id),

	},
};

module_apr_driver(qcom_q6afe_driver);
MODULE_DESCRIPTION("Q6 Audio Front End");
MODULE_LICENSE("GPL v2");
