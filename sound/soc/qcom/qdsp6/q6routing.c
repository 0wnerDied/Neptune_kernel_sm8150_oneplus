// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <dt-bindings/sound/qcom,q6asm.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/bitmap.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/cleanup.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <sound/core.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/control.h>
#include <sound/asound.h>
#include <sound/pcm_params.h>
#include "q6afe.h"
#include "q6asm.h"
#include "q6adm.h"
#include "q6dsp-common.h"
#include "q6elliptic.h"
#include "q6routing.h"
#include "q6voice.h"

#define Q6ROUTING_LEGACY_CHANNELS	32
#define Q6ROUTING_LEGACY_CHANNEL_MAX	34

struct q6routing_backend_name {
	u32 id;
	char name[24];
};

static_assert(sizeof(struct q6routing_backend_name) == 28);

#define Q6ROUTING_RX_MIXERS(id)						\
	SOC_SINGLE_EXT("MultiMedia1", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA1, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia2", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA2, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia3", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA3, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia4", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA4, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia5", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA5, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia6", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA6, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia7", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA7, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia8", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA8, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia9", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA9, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia10", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA10, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),					\
	SOC_SINGLE_EXT("MultiMedia16", id,				\
	MSM_FRONTEND_DAI_MULTIMEDIA16, 1, 0, msm_routing_get_audio_mixer,\
	msm_routing_put_audio_mixer),

#define Q6ROUTING_RX_DAPM_ROUTE(mix_name, s)	\
	{ mix_name, "MultiMedia1", "MM_DL1" },	\
	{ mix_name, "MultiMedia2", "MM_DL2" },	\
	{ mix_name, "MultiMedia3", "MM_DL3" },	\
	{ mix_name, "MultiMedia4", "MM_DL4" },	\
	{ mix_name, "MultiMedia5", "MM_DL5" },	\
	{ mix_name, "MultiMedia6", "MM_DL6" },	\
	{ mix_name, "MultiMedia7", "MM_DL7" },	\
	{ mix_name, "MultiMedia8", "MM_DL8" },	\
	{ mix_name, "MultiMedia9", "MM_DL9" },	\
	{ mix_name, "MultiMedia10", "MM_DL10" },	\
	{ mix_name, "MultiMedia16", "MM_DL16" },	\
	{ s, NULL, mix_name }

#define Q6ROUTING_COMPRESS_MIXER(id, n)						\
	SOC_SINGLE_EXT("MultiMedia" #n, id, MSM_FRONTEND_DAI_MULTIMEDIA##n, 1, 0,	\
		       msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),

#define Q6ROUTING_OFFLOAD_MIXERS(port) {						\
	Q6ROUTING_RX_MIXERS(port##_RX)						\
	Q6ROUTING_COMPRESS_MIXER(port##_RX, 11)					\
	Q6ROUTING_COMPRESS_MIXER(port##_RX, 12)					\
	Q6ROUTING_COMPRESS_MIXER(port##_RX, 13)					\
	Q6ROUTING_COMPRESS_MIXER(port##_RX, 14)					\
	Q6ROUTING_COMPRESS_MIXER(port##_RX, 15)					\
}

#define Q6ROUTING_OFFLOAD_ROUTE(port, n) \
	{ #port "_RX Audio Mixer", "MultiMedia" #n, "MM_DL" #n }

#define Q6ROUTING_TX_DAPM_ROUTE(mix_name)		\
	{ mix_name, "PRI_MI2S_TX", "PRI_MI2S_TX" },	\
	{ mix_name, "SEC_MI2S_TX", "SEC_MI2S_TX" },	\
	{ mix_name, "QUAT_MI2S_TX", "QUAT_MI2S_TX" },	\
	{ mix_name, "QUIN_MI2S_TX", "QUIN_MI2S_TX" },	\
	{ mix_name, "TERT_MI2S_TX", "TERT_MI2S_TX" },		\
	{ mix_name, "SLIMBUS_0_TX", "SLIMBUS_0_TX" },		\
	{ mix_name, "SLIMBUS_1_TX", "SLIMBUS_1_TX" },		\
	{ mix_name, "SLIMBUS_2_TX", "SLIMBUS_2_TX" },		\
	{ mix_name, "SLIMBUS_3_TX", "SLIMBUS_3_TX" },		\
	{ mix_name, "SLIMBUS_4_TX", "SLIMBUS_4_TX" },		\
	{ mix_name, "SLIMBUS_5_TX", "SLIMBUS_5_TX" },		\
	{ mix_name, "SLIMBUS_6_TX", "SLIMBUS_6_TX" },		\
	{ mix_name, "SLIM_7_TX", "SLIMBUS_7_TX" },		\
	{ mix_name, "USB_AUDIO_TX", "USB_TX" },			\
	{ mix_name, "AFE_PCM_TX", "AFE_PCM_TX" },		\
	{ mix_name, "AFE_LOOPBACK_TX", "AFE_LOOPBACK_TX" },	\
	{ mix_name, "PRIMARY_TDM_TX_0", "PRIMARY_TDM_TX_0"},	\
	{ mix_name, "PRIMARY_TDM_TX_1", "PRIMARY_TDM_TX_1"},	\
	{ mix_name, "PRIMARY_TDM_TX_2", "PRIMARY_TDM_TX_2"},	\
	{ mix_name, "PRIMARY_TDM_TX_3", "PRIMARY_TDM_TX_3"},	\
	{ mix_name, "PRIMARY_TDM_TX_4", "PRIMARY_TDM_TX_4"},	\
	{ mix_name, "PRIMARY_TDM_TX_5", "PRIMARY_TDM_TX_5"},	\
	{ mix_name, "PRIMARY_TDM_TX_6", "PRIMARY_TDM_TX_6"},	\
	{ mix_name, "PRIMARY_TDM_TX_7", "PRIMARY_TDM_TX_7"},	\
	{ mix_name, "SEC_TDM_TX_0", "SEC_TDM_TX_0"},		\
	{ mix_name, "SEC_TDM_TX_1", "SEC_TDM_TX_1"},		\
	{ mix_name, "SEC_TDM_TX_2", "SEC_TDM_TX_2"},		\
	{ mix_name, "SEC_TDM_TX_3", "SEC_TDM_TX_3"},		\
	{ mix_name, "SEC_TDM_TX_4", "SEC_TDM_TX_4"},		\
	{ mix_name, "SEC_TDM_TX_5", "SEC_TDM_TX_5"},		\
	{ mix_name, "SEC_TDM_TX_6", "SEC_TDM_TX_6"},		\
	{ mix_name, "SEC_TDM_TX_7", "SEC_TDM_TX_7"},		\
	{ mix_name, "TERT_TDM_TX_0", "TERT_TDM_TX_0"},		\
	{ mix_name, "TERT_TDM_TX_1", "TERT_TDM_TX_1"},		\
	{ mix_name, "TERT_TDM_TX_2", "TERT_TDM_TX_2"},		\
	{ mix_name, "TERT_TDM_TX_3", "TERT_TDM_TX_3"},		\
	{ mix_name, "TERT_TDM_TX_4", "TERT_TDM_TX_4"},		\
	{ mix_name, "TERT_TDM_TX_5", "TERT_TDM_TX_5"},		\
	{ mix_name, "TERT_TDM_TX_6", "TERT_TDM_TX_6"},		\
	{ mix_name, "TERT_TDM_TX_7", "TERT_TDM_TX_7"},		\
	{ mix_name, "QUAT_TDM_TX_0", "QUAT_TDM_TX_0"},		\
	{ mix_name, "QUAT_TDM_TX_1", "QUAT_TDM_TX_1"},		\
	{ mix_name, "QUAT_TDM_TX_2", "QUAT_TDM_TX_2"},		\
	{ mix_name, "QUAT_TDM_TX_3", "QUAT_TDM_TX_3"},		\
	{ mix_name, "QUAT_TDM_TX_4", "QUAT_TDM_TX_4"},		\
	{ mix_name, "QUAT_TDM_TX_5", "QUAT_TDM_TX_5"},		\
	{ mix_name, "QUAT_TDM_TX_6", "QUAT_TDM_TX_6"},		\
	{ mix_name, "QUAT_TDM_TX_7", "QUAT_TDM_TX_7"},		\
	{ mix_name, "QUIN_TDM_TX_0", "QUIN_TDM_TX_0"},		\
	{ mix_name, "QUIN_TDM_TX_1", "QUIN_TDM_TX_1"},		\
	{ mix_name, "QUIN_TDM_TX_2", "QUIN_TDM_TX_2"},		\
	{ mix_name, "QUIN_TDM_TX_3", "QUIN_TDM_TX_3"},		\
	{ mix_name, "QUIN_TDM_TX_4", "QUIN_TDM_TX_4"},		\
	{ mix_name, "QUIN_TDM_TX_5", "QUIN_TDM_TX_5"},		\
	{ mix_name, "QUIN_TDM_TX_6", "QUIN_TDM_TX_6"},		\
	{ mix_name, "QUIN_TDM_TX_7", "QUIN_TDM_TX_7"},		\
	{ mix_name, "WSA_CODEC_DMA_TX_0", "WSA_CODEC_DMA_TX_0"},	\
	{ mix_name, "WSA_CODEC_DMA_TX_1", "WSA_CODEC_DMA_TX_1"},	\
	{ mix_name, "WSA_CODEC_DMA_TX_2", "WSA_CODEC_DMA_TX_2"},	\
	{ mix_name, "VA_CODEC_DMA_TX_0", "VA_CODEC_DMA_TX_0"},	\
	{ mix_name, "VA_CODEC_DMA_TX_1", "VA_CODEC_DMA_TX_1"},	\
	{ mix_name, "VA_CODEC_DMA_TX_2", "VA_CODEC_DMA_TX_2"},	\
	{ mix_name, "TX_CODEC_DMA_TX_0", "TX_CODEC_DMA_TX_0"},	\
	{ mix_name, "TX_CODEC_DMA_TX_1", "TX_CODEC_DMA_TX_1"},	\
	{ mix_name, "TX_CODEC_DMA_TX_2", "TX_CODEC_DMA_TX_2"},	\
	{ mix_name, "TX_CODEC_DMA_TX_3", "TX_CODEC_DMA_TX_3"},	\
	{ mix_name, "TX_CODEC_DMA_TX_4", "TX_CODEC_DMA_TX_4"},	\
	{ mix_name, "TX_CODEC_DMA_TX_5", "TX_CODEC_DMA_TX_5"},	\
	{ mix_name, "LPI_MI2S_TX_0", "LPI_MI2S_TX_0" },		\
	{ mix_name, "LPI_MI2S_TX_1", "LPI_MI2S_TX_1" },		\
	{ mix_name, "LPI_MI2S_TX_2", "LPI_MI2S_TX_2" },		\
	{ mix_name, "LPI_MI2S_TX_3", "LPI_MI2S_TX_3" },		\
	{ mix_name, "LPI_MI2S_TX_4", "LPI_MI2S_TX_4" },		\
	{ mix_name, "LPI_MI2S_TX_5", "LPI_MI2S_TX_5" },		\
	{ mix_name, "LPI_MI2S_TX_6", "LPI_MI2S_TX_6" }

#define Q6ROUTING_TX_MIXERS(id)						\
	SOC_SINGLE_EXT("PRI_MI2S_TX", PRIMARY_MI2S_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_MI2S_TX", SECONDARY_MI2S_TX,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_MI2S_TX", TERTIARY_MI2S_TX,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_MI2S_TX", QUATERNARY_MI2S_TX,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_MI2S_TX", QUINARY_MI2S_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_0_TX", SLIMBUS_0_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_1_TX", SLIMBUS_1_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_2_TX", SLIMBUS_2_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_3_TX", SLIMBUS_3_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_4_TX", SLIMBUS_4_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_5_TX", SLIMBUS_5_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIMBUS_6_TX", SLIMBUS_6_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SLIM_7_TX", SLIMBUS_7_TX,				\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("USB_AUDIO_TX", USB_TX,				\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("AFE_PCM_TX", AFE_PCM_TX,				\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("AFE_LOOPBACK_TX", AFE_LOOPBACK_TX,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_0", PRIMARY_TDM_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_1", PRIMARY_TDM_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_2", PRIMARY_TDM_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_3", PRIMARY_TDM_TX_3,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_4", PRIMARY_TDM_TX_4,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_5", PRIMARY_TDM_TX_5,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_6", PRIMARY_TDM_TX_6,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("PRIMARY_TDM_TX_7", PRIMARY_TDM_TX_7,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_0", SECONDARY_TDM_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_1", SECONDARY_TDM_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_2", SECONDARY_TDM_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_3", SECONDARY_TDM_TX_3,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_4", SECONDARY_TDM_TX_4,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_5", SECONDARY_TDM_TX_5,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_6", SECONDARY_TDM_TX_6,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("SEC_TDM_TX_7", SECONDARY_TDM_TX_7,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_0", TERTIARY_TDM_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_1", TERTIARY_TDM_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_2", TERTIARY_TDM_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_3", TERTIARY_TDM_TX_3,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_4", TERTIARY_TDM_TX_4,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_5", TERTIARY_TDM_TX_5,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_6", TERTIARY_TDM_TX_6,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TERT_TDM_TX_7", TERTIARY_TDM_TX_7,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_0", QUATERNARY_TDM_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_1", QUATERNARY_TDM_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_2", QUATERNARY_TDM_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_3", QUATERNARY_TDM_TX_3,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_4", QUATERNARY_TDM_TX_4,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_5", QUATERNARY_TDM_TX_5,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_6", QUATERNARY_TDM_TX_6,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUAT_TDM_TX_7", QUATERNARY_TDM_TX_7,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_0", QUINARY_TDM_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_1", QUINARY_TDM_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_2", QUINARY_TDM_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_3", QUINARY_TDM_TX_3,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_4", QUINARY_TDM_TX_4,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_5", QUINARY_TDM_TX_5,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_6", QUINARY_TDM_TX_6,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("QUIN_TDM_TX_7", QUINARY_TDM_TX_7,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("WSA_CODEC_DMA_TX_0", WSA_CODEC_DMA_TX_0,	\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("WSA_CODEC_DMA_TX_1", WSA_CODEC_DMA_TX_1,	\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("WSA_CODEC_DMA_TX_2", WSA_CODEC_DMA_TX_2,	\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("VA_CODEC_DMA_TX_0", VA_CODEC_DMA_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("VA_CODEC_DMA_TX_1", VA_CODEC_DMA_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("VA_CODEC_DMA_TX_2", VA_CODEC_DMA_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TX_CODEC_DMA_TX_0", TX_CODEC_DMA_TX_0,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TX_CODEC_DMA_TX_1", TX_CODEC_DMA_TX_1,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TX_CODEC_DMA_TX_2", TX_CODEC_DMA_TX_2,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TX_CODEC_DMA_TX_3", TX_CODEC_DMA_TX_3,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TX_CODEC_DMA_TX_4", TX_CODEC_DMA_TX_4,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("TX_CODEC_DMA_TX_5", TX_CODEC_DMA_TX_5,		\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_0", LPI_MI2S_TX_0,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_1", LPI_MI2S_TX_1,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_2", LPI_MI2S_TX_2,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_3", LPI_MI2S_TX_3,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_4", LPI_MI2S_TX_4,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_5", LPI_MI2S_TX_5,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("LPI_MI2S_TX_6", LPI_MI2S_TX_6,			\
		id, 1, 0, msm_routing_get_audio_mixer,			\
		msm_routing_put_audio_mixer),

struct session_data {
	DECLARE_BITMAP(ports, AFE_MAX_PORTS);
	struct snd_soc_pcm_runtime *fe;
	struct route_payload map;
	struct q6copp *copps[ADM_MAX_ROUTE_COPPS];
	const struct q6routing_app_config *app_configs;
	struct mutex *app_lock;
	int perf_mode;
	u8 voice_record_taps;
	u8 voice_playback_mask;
};

struct port_data {
	int sample_rate;
	int bits_per_sample;
	int channels;
	u8 channel_map[PCM_MAX_NUM_CHANNEL];
};

enum q6routing_vi_feedback {
	Q6ROUTING_VI_ZERO,
	Q6ROUTING_VI_QUAT_TX,
};

enum q6routing_ec_ref_param {
	Q6ROUTING_EC_REF_CHANNELS,
	Q6ROUTING_EC_REF_FORMAT,
	Q6ROUTING_EC_REF_RATE,
	Q6ROUTING_EC_REF_PARAMS,
};

struct msm_routing_data {
	struct session_data sessions[SNDRV_PCM_STREAM_LAST + 1][Q6ASM_NUM_FRONTENDS];
	struct port_data port_data[AFE_MAX_PORTS];
	struct device *dev;
	struct mutex lock;
	struct mutex mixer_lock; /* Serializes DAPM changes and their ADM updates. */
	unsigned int slim7_adm_channels;
	unsigned int ec_ref_rx[Q6ASM_NUM_FRONTENDS];
	unsigned int ec_ref_params[Q6ROUTING_EC_REF_PARAMS];
	struct device *vi_afe;
	enum q6routing_vi_feedback vi_feedback;
	u8 voice_playback_ref[Q6VOICE_MODES];
	struct q6adm_channel_mixer ch_mixer;
	u8 ch_mixer_input_be[Q6ADM_CHMIXER_MAX_CHANNELS];
	bool hifi_filter;
	unsigned long port_mixer_state;
};

static const struct {
	const char *name;
	int port_id;
} q6routing_ec_ref_ports[] = {
	{ "None", -1 },
	{ "SLIM_RX", SLIMBUS_0_RX },
	{ "I2S_RX", PRIMARY_MI2S_RX },
	{ "PRI_MI2S_TX", PRIMARY_MI2S_TX },
	{ "SEC_MI2S_TX", SECONDARY_MI2S_TX },
	{ "TERT_MI2S_TX", TERTIARY_MI2S_TX },
	{ "QUAT_MI2S_TX", QUATERNARY_MI2S_TX },
	{ "SEC_I2S_RX", SECONDARY_MI2S_RX },
	{ "PROXY_RX", AFE_PCM_RX },
	{ "SLIM_5_RX", SLIMBUS_5_RX },
	{ "SLIM_1_TX", SLIMBUS_1_TX },
	{ "QUAT_TDM_TX_1", QUATERNARY_TDM_TX_1 },
	{ "QUAT_TDM_RX_0", QUATERNARY_TDM_RX_0 },
	{ "QUAT_TDM_RX_1", QUATERNARY_TDM_RX_1 },
	{ "QUAT_TDM_RX_2", QUATERNARY_TDM_RX_2 },
	{ "SLIM_6_RX", SLIMBUS_6_RX },
	{ "TERT_MI2S_RX", TERTIARY_MI2S_RX },
	{ "QUAT_MI2S_RX", QUATERNARY_MI2S_RX },
	{ "TERT_TDM_TX_0", TERTIARY_TDM_TX_0 },
	{ "USB_AUDIO_RX", USB_RX },
	{ "DISPLAY_PORT", DISPLAY_PORT_RX },
	{ "SLIM_7_RX", SLIMBUS_7_RX },
};

static const char * const q6routing_ec_ref_names[] = {
	"None", "SLIM_RX", "I2S_RX", "PRI_MI2S_TX", "SEC_MI2S_TX",
	"TERT_MI2S_TX", "QUAT_MI2S_TX", "SEC_I2S_RX", "PROXY_RX",
	"SLIM_5_RX", "SLIM_1_TX", "QUAT_TDM_TX_1", "QUAT_TDM_RX_0",
	"QUAT_TDM_RX_1", "QUAT_TDM_RX_2", "SLIM_6_RX", "TERT_MI2S_RX",
	"QUAT_MI2S_RX", "TERT_TDM_TX_0", "USB_AUDIO_RX", "DISPLAY_PORT",
	"SLIM_7_RX",
};

static_assert(ARRAY_SIZE(q6routing_ec_ref_ports) == ARRAY_SIZE(q6routing_ec_ref_names));

static struct msm_routing_data *routing_data;

/* Vendor machine-driver indices used by the Guacamole Android mixer ABI. */
static const struct {
	struct q6routing_backend_name legacy;
	int port_id;
} q6routing_legacy_ports[] = {
	{ { 2, "SLIMBUS_0_RX" }, SLIMBUS_0_RX },
	{ { 3, "SLIMBUS_0_TX" }, SLIMBUS_0_TX },
	{ { 9, "RT_PROXY_DAI_001_RX" }, AFE_PCM_RX },
	{ { 10, "RT_PROXY_DAI_002_TX" }, AFE_PCM_TX },
	{ { 21, "SLIMBUS_1_TX" }, SLIMBUS_1_TX },
	{ { 29, "SLIMBUS_5_TX" }, SLIMBUS_5_TX },
	{ { 30, "SLIMBUS_6_RX" }, SLIMBUS_6_RX },
	{ { 32, "SLIMBUS_7_RX" }, SLIMBUS_7_RX },
	{ { 33, "SLIMBUS_7_TX" }, SLIMBUS_7_TX },
	{ { 39, "QUAT_MI2S_RX" }, QUATERNARY_MI2S_RX },
	{ { 40, "QUAT_MI2S_TX" }, QUATERNARY_MI2S_TX },
	{ { 136, "USB_AUDIO_RX" }, USB_RX },
	{ { 137, "USB_AUDIO_TX" }, USB_TX },
	{ { 138, "DISPLAY_PORT" }, DISPLAY_PORT_RX },
	{ { 15, "INCALL_RECORD_RX" }, VOICE_RECORD_RX },
	{ { 16, "INCALL_RECORD_TX" }, VOICE_RECORD_TX },
};

static_assert(ARRAY_SIZE(q6routing_legacy_ports) == Q6ROUTING_LEGACY_BACKENDS);

int q6routing_legacy_backend_index(int legacy_be, int stream_type)
{
	bool playback = stream_type == SNDRV_PCM_STREAM_PLAYBACK;
	int i;

	for (i = 0; i < ARRAY_SIZE(q6routing_legacy_ports); i++) {
		if (q6routing_legacy_ports[i].legacy.id == legacy_be &&
		    q6afe_port_is_playback(q6routing_legacy_ports[i].port_id) == playback)
			return i;
	}

	return -EINVAL;
}
EXPORT_SYMBOL_GPL(q6routing_legacy_backend_index);

int q6routing_legacy_port_index(int port_id)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(q6routing_legacy_ports); i++)
		if (q6routing_legacy_ports[i].port_id == port_id)
			return i;
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(q6routing_legacy_port_index);

static struct q6copp *q6routing_open_copp(struct msm_routing_data *data,
					const struct session_data *session,
					int fedai_id, int port_id, int path,
					int *adm_port_out)
{
	const struct port_data *port = &data->port_data[port_id];
	struct q6adm_audproc_key key = {};
	int adm_port_id = port_id;
	int rate = port->sample_rate;
	int bits_per_sample = port->bits_per_sample;
	int channels = port->channels;
	int index = q6routing_legacy_port_index(port_id);
	int ec_ref_port = -1;

	if (!channels || !rate)
		return ERR_PTR(-EINVAL);
	if (port_id == SLIMBUS_7_RX && data->slim7_adm_channels)
		channels = data->slim7_adm_channels;
	if (path != ADM_PATH_PLAYBACK &&
	    fedai_id >= 0 && fedai_id < Q6ASM_NUM_FRONTENDS) {
		unsigned int ec_idx = data->ec_ref_rx[fedai_id];

		if (ec_idx < ARRAY_SIZE(q6routing_ec_ref_ports))
			ec_ref_port = q6routing_ec_ref_ports[ec_idx].port_id;
	}
	if (port_id == AFE_LOOPBACK_TX) {
		if (ec_ref_port < 0)
			return ERR_PTR(-EINVAL);
		adm_port_id = ec_ref_port;
		ec_ref_port = -1;
		index = -1;
	}
	if (session->app_configs && index >= 0) {
		const struct q6routing_app_config *config = &session->app_configs[index];

		guard(mutex)(session->app_lock);
		key.acdb_id = config->acdb_id;
		key.app_type = config->app_type;
		key.sample_rate = config->sample_rate;
		key.path = path == ADM_PATH_PLAYBACK ? Q6ADM_CAL_RX : Q6ADM_CAL_TX;
		if (key.app_type && key.sample_rate)
			rate = key.sample_rate;
	}

	if (adm_port_out)
		*adm_port_out = adm_port_id;

	if (data->hifi_filter &&
	    (port->sample_rate == 384000 || port->sample_rate == 352800) &&
	    port->bits_per_sample == 32)
		bits_per_sample = 32;

	return q6adm_open(data->dev, adm_port_id, path, rate, channels,
			  NULL_COPP_TOPOLOGY, session->perf_mode, bits_per_sample,
			  port->channel_map,
			  key.app_type && key.acdb_id ? &key : NULL,
			  ec_ref_port);
}

static int q6routing_sync_voice_playback(struct msm_routing_data *data,
					 struct session_data *session, u8 next_mask)
{
	u8 old_mask = session->voice_playback_mask;
	int m, ret;

	if (!IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE) || next_mask == old_mask)
		return 0;

	for (m = 0; m < Q6VOICE_MODES; m++) {
		bool had = !!(old_mask & BIT(m));
		bool want = !!(next_mask & BIT(m));

		if (had == want)
			continue;
		if (want) {
			if (!data->voice_playback_ref[m]) {
				ret = q6voice_playback_route(m, true);
				if (ret)
					goto rollback;
			}
			data->voice_playback_ref[m]++;
		} else if (data->voice_playback_ref[m]) {
			data->voice_playback_ref[m]--;
			if (!data->voice_playback_ref[m])
				q6voice_playback_route(m, false);
		}
	}
	session->voice_playback_mask = next_mask;
	return 0;

rollback:
	for (m--; m >= 0; m--) {
		bool had = !!(old_mask & BIT(m));
		bool want = !!(next_mask & BIT(m));

		if (had == want)
			continue;
		if (want && data->voice_playback_ref[m]) {
			data->voice_playback_ref[m]--;
			if (!data->voice_playback_ref[m])
				q6voice_playback_route(m, false);
		} else if (had) {
			if (!data->voice_playback_ref[m])
				q6voice_playback_route(m, true);
			data->voice_playback_ref[m]++;
		}
	}
	return ret;
}

static const struct {
	const char *name;
	int port_id;
} q6routing_chmixer_inputs[] = {
	{ "ZERO", -1 },
	{ "SLIM_0_TX", SLIMBUS_0_TX },
	{ "SLIM_1_TX", SLIMBUS_1_TX },
	{ "SLIM_2_TX", SLIMBUS_2_TX },
	{ "SLIM_5_TX", SLIMBUS_5_TX },
	{ "SLIM_7_TX", SLIMBUS_7_TX },
	{ "QUAT_MI2S_TX", QUATERNARY_MI2S_TX },
	{ "AFE_PCM_TX", AFE_PCM_TX },
	{ "USB_AUDIO_TX", USB_TX },
	{ "AFE_LOOPBACK_TX", AFE_LOOPBACK_TX },
};

static const char * const q6routing_chmixer_input_names[] = {
	"ZERO", "SLIM_0_TX", "SLIM_1_TX", "SLIM_2_TX", "SLIM_5_TX",
	"SLIM_7_TX", "QUAT_MI2S_TX", "AFE_PCM_TX", "USB_AUDIO_TX",
	"AFE_LOOPBACK_TX",
};

static_assert(ARRAY_SIZE(q6routing_chmixer_inputs) ==
	      ARRAY_SIZE(q6routing_chmixer_input_names));

static int q6routing_apply_channel_mixer(struct msm_routing_data *data,
					 const struct session_data *session,
					 int path, struct q6copp * const *copps,
					 const int *copp_be_ids, int num_copps)
{
	struct q6adm_channel_mixer mixer = data->ch_mixer;
	unsigned int i;
	int j, ret;

	if (!mixer.enable)
		return 0;

	for (i = 0; i < Q6ADM_CHMIXER_MAX_CHANNELS; i++) {
		u8 sel = data->ch_mixer_input_be[i];
		int be_port;

		if (!sel || sel >= ARRAY_SIZE(q6routing_chmixer_inputs))
			break;
		be_port = q6routing_chmixer_inputs[sel].port_id;
		if (be_port < 0 || be_port >= AFE_MAX_PORTS)
			continue;
		mixer.input_channels[i] = data->port_data[be_port].channels;
		for (j = 0; j < num_copps; j++) {
			if (copp_be_ids[j] != be_port)
				continue;
			ret = q6adm_set_channel_mixer(data->dev, copps[j],
						      session->map.session_id,
						      path, &mixer, i);
			if (ret)
				return ret;
			break;
		}
	}
	return 0;
}

static int q6routing_apply(struct msm_routing_data *data, struct session_data *session,
			   int stream_type, bool initial, int required_port)
{
	struct route_payload payload = { .session_id = session->map.session_id };
	struct q6copp *copps[ADM_MAX_ROUTE_COPPS] = {};
	int copp_be_ids[ADM_MAX_ROUTE_COPPS] = {};
	DECLARE_BITMAP(ports, AFE_MAX_PORTS);
	struct snd_soc_dpcm *dpcm;
	unsigned int port_id;
	int fedai_id = session - data->sessions[stream_type];
	u8 record_taps = 0;
	int path, ret, i;

	snd_soc_dpcm_mutex_assert_held(session->fe);
	lockdep_assert_held(&data->lock);

	path = stream_type == SNDRV_PCM_STREAM_PLAYBACK ?
		ADM_PATH_PLAYBACK : ADM_PATH_LIVE_REC;
	if (session->fe->dai_link->dynamic) {
		bitmap_zero(ports, AFE_MAX_PORTS);
		for_each_dpcm_be(session->fe, stream_type, dpcm) {
			port_id = snd_soc_rtd_to_cpu(dpcm->be, 0)->id;
			if (port_id < AFE_MAX_PORTS && test_bit(port_id, session->ports))
				__set_bit(port_id, ports);
		}
	} else {
		bitmap_copy(ports, session->ports, AFE_MAX_PORTS);
	}

	if (initial && bitmap_empty(ports, AFE_MAX_PORTS))
		return -EINVAL;
	if (required_port >= 0 && !test_bit(required_port, ports))
		return -ENODEV;
	if (bitmap_weight(ports, AFE_MAX_PORTS) > ARRAY_SIZE(copps))
		return -ENOSPC;

	for_each_set_bit(port_id, ports, AFE_MAX_PORTS) {
		int index = payload.num_copps;
		int adm_port_id = port_id;
		struct q6copp *copp;

		copp = q6routing_open_copp(data, session, fedai_id, port_id, path,
					   &adm_port_id);
		if (IS_ERR(copp)) {
			ret = PTR_ERR(copp);
			goto close_new;
		}

		copps[index] = copp;
		copp_be_ids[index] = port_id;
		payload.port_id[index] = adm_port_id;
		payload.copp_idx[index] = q6adm_get_copp_id(copp);
		payload.num_copps++;
	}

	if (payload.num_copps) {
		ret = q6adm_matrix_map(data->dev, path, payload, false);
		if (ret < 0)
			goto restore_map;
		if (fedai_id == MSM_FRONTEND_DAI_MULTIMEDIA1) {
			ret = q6routing_apply_channel_mixer(data, session, path,
							    copps, copp_be_ids,
							    payload.num_copps);
			if (ret < 0)
				goto restore_map;
		}
	}

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE) &&
	    stream_type == SNDRV_PCM_STREAM_CAPTURE &&
	    fedai_id == MSM_FRONTEND_DAI_MULTIMEDIA9) {
		if (test_bit(VOICE_RECORD_TX, ports))
			record_taps |= Q6VOICE_RECORD_UPLINK;
		if (test_bit(VOICE_RECORD_RX, ports))
			record_taps |= Q6VOICE_RECORD_DOWNLINK;
		if (record_taps != session->voice_record_taps) {
			ret = q6voice_record_route(record_taps);
			if (ret)
				goto restore_map;
			session->voice_record_taps = record_taps;
		}
	}

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE) &&
	    stream_type == SNDRV_PCM_STREAM_PLAYBACK) {
		u8 playback_mask = 0;

		if (test_bit(VOICE_PLAYBACK_TX, ports))
			playback_mask |= BIT(Q6VOICE_MMODE1);
		if (test_bit(VOICE2_PLAYBACK_TX, ports))
			playback_mask |= BIT(Q6VOICE_MMODE2);
		ret = q6routing_sync_voice_playback(data, session, playback_mask);
		if (ret)
			goto restore_map;
	}

	for (i = 0; i < session->map.num_copps; i++)
		q6adm_close(data->dev, session->copps[i]);
	session->map = payload;
	memcpy(session->copps, copps, sizeof(copps));
	return 0;

restore_map:
	if (session->map.num_copps)
		q6adm_matrix_map(data->dev, path, session->map, false);
close_new:
	for (i = 0; i < payload.num_copps; i++)
		q6adm_close(data->dev, copps[i]);
	return ret;
}

/**
 * q6routing_stream_open() - Register a new stream for route setup
 *
 * @fe: Frontend runtime with the DPCM mutex held.
 * @fedai_id: Frontend dai id.
 * @perf_mode: Performance mode.
 * @stream_id: ASM stream id to map.
 * @stream_type: Direction of stream
 * @app_configs: optional Android application configurations for each backend
 * @app_lock: protects the application configurations during route changes
 *
 * Return: A negative error code or zero on success.
 */
int q6routing_stream_open(struct snd_soc_pcm_runtime *fe, int fedai_id, int perf_mode,
			  int stream_id, int stream_type,
			  const struct q6routing_app_config *app_configs,
			  struct mutex *app_lock)
{
	struct msm_routing_data *data = routing_data;
	struct session_data *session;
	int ret;

	if (!data)
		return -ENODEV;
	if (fedai_id < 0 || fedai_id >= Q6ASM_NUM_FRONTENDS ||
	    stream_id < 1 || stream_id > MAX_SESSIONS ||
	    stream_type < 0 || stream_type > SNDRV_PCM_STREAM_LAST)
		return -EINVAL;

	guard(mutex)(&data->lock);
	session = &data->sessions[stream_type][fedai_id];
	if (session->fe)
		return -EBUSY;

	session->fe = fe;
	session->map.session_id = stream_id;
	session->perf_mode = perf_mode;
	session->app_configs = app_configs;
	session->app_lock = app_lock;
	ret = q6routing_apply(data, session, stream_type, true, -1);
	if (ret < 0) {
		session->fe = NULL;
		session->map.session_id = 0;
		session->app_configs = NULL;
		session->app_lock = NULL;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6routing_stream_open);

/**
 * q6routing_stream_close() - Deregister a stream
 *
 * @fedai_id: Frontend dai id.
 * @stream_id: ASM stream id.
 * @stream_type: Direction of stream.
 */
void q6routing_stream_close(int fedai_id, int stream_id, int stream_type)
{
	struct msm_routing_data *data = routing_data;
	struct session_data *session;
	int i;

	if (!data || fedai_id < 0 || fedai_id >= Q6ASM_NUM_FRONTENDS ||
	    stream_type < 0 || stream_type > SNDRV_PCM_STREAM_LAST)
		return;

	guard(mutex)(&data->lock);
	session = &data->sessions[stream_type][fedai_id];
	if (!session->fe || session->map.session_id != stream_id)
		return;

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE) && session->voice_record_taps) {
		q6voice_record_close();
		session->voice_record_taps = 0;
	}
	q6routing_sync_voice_playback(data, session, 0);
	for (i = 0; i < session->map.num_copps; i++)
		q6adm_close(data->dev, session->copps[i]);
	session->map.num_copps = 0;
	session->map.session_id = 0;
	session->fe = NULL;
	session->app_configs = NULL;
	session->app_lock = NULL;
}
EXPORT_SYMBOL_GPL(q6routing_stream_close);

static int msm_routing_mixer_stream(const struct soc_mixer_control *mc)
{
	return q6afe_port_is_playback(mc->reg) ?
		SNDRV_PCM_STREAM_PLAYBACK : SNDRV_PCM_STREAM_CAPTURE;
}

static int msm_routing_get_audio_mixer(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	struct soc_mixer_control *mc =
	    (struct soc_mixer_control *)kcontrol->private_value;
	struct snd_soc_component *c = snd_soc_dapm_to_component(dapm);
	struct msm_routing_data *data = dev_get_drvdata(c->dev);
	int stream_type = msm_routing_mixer_stream(mc);
	struct session_data *session = &data->sessions[stream_type][mc->shift];

	guard(mutex)(&data->lock);
	ucontrol->value.integer.value[0] = test_bit(mc->reg, session->ports);

	return 0;
}

static int msm_routing_put_audio_mixer(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	struct snd_soc_card *card = snd_soc_dapm_to_card(dapm);
	struct snd_soc_component *c = snd_soc_dapm_to_component(dapm);
	struct msm_routing_data *data = dev_get_drvdata(c->dev);
	struct soc_mixer_control *mc =
		    (struct soc_mixer_control *)kcontrol->private_value;
	int stream_type = msm_routing_mixer_stream(mc);
	struct session_data *session = &data->sessions[stream_type][mc->shift];
	long connect = ucontrol->value.integer.value[0];
	int ret;

	if (connect < 0 || connect > 1)
		return -EINVAL;

	guard(mutex)(&data->mixer_lock);
	scoped_guard(mutex, &data->lock) {
		if (test_bit(mc->reg, session->ports) == connect)
			return 0;
		__assign_bit(mc->reg, session->ports, connect);
	}
	snd_soc_dapm_mixer_update_power(dapm, kcontrol, connect, NULL);

	snd_soc_dpcm_mutex_lock(card);
	scoped_guard(mutex, &data->lock) {
		ret = session->fe ? q6routing_apply(data, session, stream_type, false,
						  connect ? mc->reg : -1) : 0;
		if (ret < 0)
			__assign_bit(mc->reg, session->ports, !connect);
	}
	snd_soc_dpcm_mutex_unlock(card);

	if (ret < 0) {
		snd_soc_dapm_mixer_update_power(dapm, kcontrol, !connect, NULL);
		return ret;
	}

	return 1;
}

static const struct snd_kcontrol_new usb_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(USB);

static const struct snd_kcontrol_new afe_proxy_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(AFE_PCM);

#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
#define Q6ROUTING_INCALL_MUSIC_MIXERS(id) {					\
	SOC_SINGLE_EXT("MultiMedia1", id, MSM_FRONTEND_DAI_MULTIMEDIA1,		\
		       1, 0, msm_routing_get_audio_mixer,			\
		       msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("MultiMedia2", id, MSM_FRONTEND_DAI_MULTIMEDIA2,		\
		       1, 0, msm_routing_get_audio_mixer,			\
		       msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("MultiMedia5", id, MSM_FRONTEND_DAI_MULTIMEDIA5,		\
		       1, 0, msm_routing_get_audio_mixer,			\
		       msm_routing_put_audio_mixer),				\
	SOC_SINGLE_EXT("MultiMedia9", id, MSM_FRONTEND_DAI_MULTIMEDIA9,		\
		       1, 0, msm_routing_get_audio_mixer,			\
		       msm_routing_put_audio_mixer),				\
}

static const struct snd_kcontrol_new incall_music_rx_mixer_controls[] =
	Q6ROUTING_INCALL_MUSIC_MIXERS(VOICE_PLAYBACK_TX);

static const struct snd_kcontrol_new incall_music2_rx_mixer_controls[] =
	Q6ROUTING_INCALL_MUSIC_MIXERS(VOICE2_PLAYBACK_TX);
#endif

static const struct snd_kcontrol_new hdmi_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(HDMI_RX) };

static const struct snd_kcontrol_new display_port_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(DISPLAY_PORT);

static const struct snd_kcontrol_new primary_mi2s_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_MI2S_RX) };

static const struct snd_kcontrol_new secondary_mi2s_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_MI2S_RX) };

static const struct snd_kcontrol_new quaternary_mi2s_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_MI2S_RX)
	Q6ROUTING_COMPRESS_MIXER(QUATERNARY_MI2S_RX, 11)
	Q6ROUTING_COMPRESS_MIXER(QUATERNARY_MI2S_RX, 12)
	Q6ROUTING_COMPRESS_MIXER(QUATERNARY_MI2S_RX, 13)
	Q6ROUTING_COMPRESS_MIXER(QUATERNARY_MI2S_RX, 14)
	Q6ROUTING_COMPRESS_MIXER(QUATERNARY_MI2S_RX, 15)
	SOC_DAPM_SINGLE_VIRT("Ultrasound", 1),
};

static const struct snd_kcontrol_new quinary_mi2s_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_MI2S_RX) };

static const struct snd_kcontrol_new tertiary_mi2s_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_MI2S_RX) };

static const struct snd_kcontrol_new slimbus_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(SLIMBUS_0);

static const struct snd_kcontrol_new slimbus_1_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SLIMBUS_1_RX) };

static const struct snd_kcontrol_new slimbus_2_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(SLIMBUS_2);

static const struct snd_kcontrol_new slimbus_3_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SLIMBUS_3_RX) };

static const struct snd_kcontrol_new slimbus_4_rx_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SLIMBUS_4_RX) };

static const struct snd_kcontrol_new slimbus_5_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(SLIMBUS_5);

static const struct snd_kcontrol_new slimbus_6_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(SLIMBUS_6);

static const struct snd_kcontrol_new slimbus_7_rx_mixer_controls[] =
	Q6ROUTING_OFFLOAD_MIXERS(SLIMBUS_7);

static const struct snd_kcontrol_new pri_tdm_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_0) };

static const struct snd_kcontrol_new pri_tdm_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_1) };

static const struct snd_kcontrol_new pri_tdm_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_2) };

static const struct snd_kcontrol_new pri_tdm_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_3) };

static const struct snd_kcontrol_new pri_tdm_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_4) };

static const struct snd_kcontrol_new pri_tdm_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_5) };

static const struct snd_kcontrol_new pri_tdm_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_6) };

static const struct snd_kcontrol_new pri_tdm_rx_7_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(PRIMARY_TDM_RX_7) };

static const struct snd_kcontrol_new sec_tdm_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_0) };

static const struct snd_kcontrol_new sec_tdm_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_1) };

static const struct snd_kcontrol_new sec_tdm_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_2) };

static const struct snd_kcontrol_new sec_tdm_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_3) };

static const struct snd_kcontrol_new sec_tdm_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_4) };

static const struct snd_kcontrol_new sec_tdm_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_5) };

static const struct snd_kcontrol_new sec_tdm_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_6) };

static const struct snd_kcontrol_new sec_tdm_rx_7_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(SECONDARY_TDM_RX_7) };

static const struct snd_kcontrol_new tert_tdm_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_0) };

static const struct snd_kcontrol_new tert_tdm_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_1) };

static const struct snd_kcontrol_new tert_tdm_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_2) };

static const struct snd_kcontrol_new tert_tdm_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_3) };

static const struct snd_kcontrol_new tert_tdm_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_4) };

static const struct snd_kcontrol_new tert_tdm_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_5) };

static const struct snd_kcontrol_new tert_tdm_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_6) };

static const struct snd_kcontrol_new tert_tdm_rx_7_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(TERTIARY_TDM_RX_7) };

static const struct snd_kcontrol_new quat_tdm_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_0) };

static const struct snd_kcontrol_new quat_tdm_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_1) };

static const struct snd_kcontrol_new quat_tdm_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_2) };

static const struct snd_kcontrol_new quat_tdm_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_3) };

static const struct snd_kcontrol_new quat_tdm_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_4) };

static const struct snd_kcontrol_new quat_tdm_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_5) };

static const struct snd_kcontrol_new quat_tdm_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_6) };

static const struct snd_kcontrol_new quat_tdm_rx_7_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUATERNARY_TDM_RX_7) };

static const struct snd_kcontrol_new quin_tdm_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_0) };

static const struct snd_kcontrol_new quin_tdm_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_1) };

static const struct snd_kcontrol_new quin_tdm_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_2) };

static const struct snd_kcontrol_new quin_tdm_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_3) };

static const struct snd_kcontrol_new quin_tdm_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_4) };

static const struct snd_kcontrol_new quin_tdm_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_5) };

static const struct snd_kcontrol_new quin_tdm_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_6) };

static const struct snd_kcontrol_new quin_tdm_rx_7_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(QUINARY_TDM_RX_7) };

static const struct snd_kcontrol_new wsa_codec_dma_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(WSA_CODEC_DMA_RX_0) };

static const struct snd_kcontrol_new wsa_codec_dma_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(WSA_CODEC_DMA_RX_1) };

static const struct snd_kcontrol_new rx_codec_dma_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_0) };

static const struct snd_kcontrol_new rx_codec_dma_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_1) };

static const struct snd_kcontrol_new rx_codec_dma_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_2) };

static const struct snd_kcontrol_new rx_codec_dma_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_3) };

static const struct snd_kcontrol_new rx_codec_dma_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_4) };

static const struct snd_kcontrol_new rx_codec_dma_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_5) };

static const struct snd_kcontrol_new rxcodec_dma_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_6) };

static const struct snd_kcontrol_new rx_codec_dma_rx_7_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(RX_CODEC_DMA_RX_7) };

static const struct snd_kcontrol_new lpi_mi2s_rx_0_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_0) };

static const struct snd_kcontrol_new lpi_mi2s_rx_1_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_1) };

static const struct snd_kcontrol_new lpi_mi2s_rx_2_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_2) };

static const struct snd_kcontrol_new lpi_mi2s_rx_3_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_3) };

static const struct snd_kcontrol_new lpi_mi2s_rx_4_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_4) };

static const struct snd_kcontrol_new lpi_mi2s_rx_5_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_5) };

static const struct snd_kcontrol_new lpi_mi2s_rx_6_mixer_controls[] = {
	Q6ROUTING_RX_MIXERS(LPI_MI2S_RX_6) };

static const struct snd_kcontrol_new mmul1_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA1)
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	SOC_SINGLE_EXT("VOC_REC_UL", VOICE_RECORD_TX, MSM_FRONTEND_DAI_MULTIMEDIA1,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
	SOC_SINGLE_EXT("VOC_REC_DL", VOICE_RECORD_RX, MSM_FRONTEND_DAI_MULTIMEDIA1,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
#endif
};

static const struct snd_kcontrol_new mmul2_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA2) };

static const struct snd_kcontrol_new mmul3_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA3) };

static const struct snd_kcontrol_new mmul4_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA4) };

static const struct snd_kcontrol_new mmul5_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA5) };

static const struct snd_kcontrol_new mmul6_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA6) };

static const struct snd_kcontrol_new mmul7_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA7) };

static const struct snd_kcontrol_new mmul8_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA8)
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	SOC_SINGLE_EXT("VOC_REC_UL", VOICE_RECORD_TX, MSM_FRONTEND_DAI_MULTIMEDIA8,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
	SOC_SINGLE_EXT("VOC_REC_DL", VOICE_RECORD_RX, MSM_FRONTEND_DAI_MULTIMEDIA8,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
#endif
};

static const struct snd_kcontrol_new mmul9_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA9)
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	SOC_SINGLE_EXT("VOC_REC_UL", VOICE_RECORD_TX, MSM_FRONTEND_DAI_MULTIMEDIA9,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
	SOC_SINGLE_EXT("VOC_REC_DL", VOICE_RECORD_RX, MSM_FRONTEND_DAI_MULTIMEDIA9,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
#endif
};

static const struct snd_kcontrol_new mmul10_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA10) };

static const struct snd_kcontrol_new mmul16_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA16) };

static const struct snd_kcontrol_new mmul17_mixer_controls[] = {
	Q6ROUTING_TX_MIXERS(MSM_FRONTEND_DAI_MULTIMEDIA17)
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	SOC_SINGLE_EXT("VOC_REC_UL", VOICE_RECORD_TX, MSM_FRONTEND_DAI_MULTIMEDIA17,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
	SOC_SINGLE_EXT("VOC_REC_DL", VOICE_RECORD_RX, MSM_FRONTEND_DAI_MULTIMEDIA17,
		       1, 0, msm_routing_get_audio_mixer, msm_routing_put_audio_mixer),
#endif
};

static const struct snd_soc_dapm_widget msm_qdsp6_widgets[] = {
	SND_SOC_DAPM_AIF_IN("AFE_PCM_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("AFE_PCM_TX", NULL, 0, SND_SOC_NOPM, 0, 0),

	/* Mixer definitions */
	SND_SOC_DAPM_MIXER("HDMI Mixer", SND_SOC_NOPM, 0, 0,
			   hdmi_mixer_controls,
			   ARRAY_SIZE(hdmi_mixer_controls)),

	SND_SOC_DAPM_MIXER("DISPLAY_PORT_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   display_port_mixer_controls,
			   ARRAY_SIZE(display_port_mixer_controls)),

	SND_SOC_DAPM_MIXER("SLIMBUS_0_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_1_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_1_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_1_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_2_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_2_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_2_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_3_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_3_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_3_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_4_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_4_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_4_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_5_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_5_rx_mixer_controls,
			    ARRAY_SIZE(slimbus_5_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_6_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_6_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_6_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_7_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_7_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_7_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRI_MI2S_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   primary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(primary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_MI2S_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   secondary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(secondary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_MI2S_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   quaternary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(quaternary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_MI2S_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   quinary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(quinary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_MI2S_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   tertiary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(tertiary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_0_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_1_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_2_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_3_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_4_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_5_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_6_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRIMARY_TDM_RX_7 Audio Mixer", SND_SOC_NOPM, 0, 0,
				pri_tdm_rx_7_mixer_controls,
				ARRAY_SIZE(pri_tdm_rx_7_mixer_controls)),

	SND_SOC_DAPM_MIXER("SEC_TDM_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_0_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_1_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_2_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_3_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_4_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_5_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_6_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_TDM_RX_7 Audio Mixer", SND_SOC_NOPM, 0, 0,
				sec_tdm_rx_7_mixer_controls,
				ARRAY_SIZE(sec_tdm_rx_7_mixer_controls)),

	SND_SOC_DAPM_MIXER("TERT_TDM_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_0_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_1_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_2_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_3_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_4_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_5_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_6_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_TDM_RX_7 Audio Mixer", SND_SOC_NOPM, 0, 0,
				tert_tdm_rx_7_mixer_controls,
				ARRAY_SIZE(tert_tdm_rx_7_mixer_controls)),

	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_0_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_1_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_2_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_3_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_4_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_5_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_6_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_TDM_RX_7 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quat_tdm_rx_7_mixer_controls,
				ARRAY_SIZE(quat_tdm_rx_7_mixer_controls)),

	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_0_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_1_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_2_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_3_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_4_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_5_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_6_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_TDM_RX_7 Audio Mixer", SND_SOC_NOPM, 0, 0,
				quin_tdm_rx_7_mixer_controls,
				ARRAY_SIZE(quin_tdm_rx_7_mixer_controls)),

	SND_SOC_DAPM_MIXER("WSA_CODEC_DMA_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
		wsa_codec_dma_rx_0_mixer_controls,
		ARRAY_SIZE(wsa_codec_dma_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("WSA_CODEC_DMA_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
		wsa_codec_dma_rx_1_mixer_controls,
		ARRAY_SIZE(wsa_codec_dma_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_0_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_1_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_2_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_3_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_4_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_5_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rxcodec_dma_rx_6_mixer_controls,
		ARRAY_SIZE(rxcodec_dma_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_7 Audio Mixer", SND_SOC_NOPM, 0, 0,
		rx_codec_dma_rx_7_mixer_controls,
		ARRAY_SIZE(rx_codec_dma_rx_7_mixer_controls)),
	SND_SOC_DAPM_MIXER("USB_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   usb_rx_mixer_controls,
			   ARRAY_SIZE(usb_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("AFE_PCM_RX Audio Mixer", SND_SOC_NOPM, 0, 0,
			   afe_proxy_rx_mixer_controls,
			   ARRAY_SIZE(afe_proxy_rx_mixer_controls)),
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	SND_SOC_DAPM_MIXER("Incall_Music Audio Mixer", SND_SOC_NOPM, 0, 0,
			   incall_music_rx_mixer_controls,
			   ARRAY_SIZE(incall_music_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("Incall_Music_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
			   incall_music2_rx_mixer_controls,
			   ARRAY_SIZE(incall_music2_rx_mixer_controls)),
#endif
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_0 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_0_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_0_mixer_controls)),
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_1 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_1_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_1_mixer_controls)),
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_2 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_2_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_2_mixer_controls)),
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_3 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_3_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_3_mixer_controls)),
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_4 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_4_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_4_mixer_controls)),
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_5 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_5_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_5_mixer_controls)),
	SND_SOC_DAPM_MIXER("LPI_MI2S_RX_6 Audio Mixer", SND_SOC_NOPM, 0, 0,
		lpi_mi2s_rx_6_mixer_controls,
		ARRAY_SIZE(lpi_mi2s_rx_6_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia1 Mixer", SND_SOC_NOPM, 0, 0,
		mmul1_mixer_controls, ARRAY_SIZE(mmul1_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia2 Mixer", SND_SOC_NOPM, 0, 0,
		mmul2_mixer_controls, ARRAY_SIZE(mmul2_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia3 Mixer", SND_SOC_NOPM, 0, 0,
		mmul3_mixer_controls, ARRAY_SIZE(mmul3_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia4 Mixer", SND_SOC_NOPM, 0, 0,
		mmul4_mixer_controls, ARRAY_SIZE(mmul4_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia5 Mixer", SND_SOC_NOPM, 0, 0,
		mmul5_mixer_controls, ARRAY_SIZE(mmul5_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia6 Mixer", SND_SOC_NOPM, 0, 0,
		mmul6_mixer_controls, ARRAY_SIZE(mmul6_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia7 Mixer", SND_SOC_NOPM, 0, 0,
		mmul7_mixer_controls, ARRAY_SIZE(mmul7_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia8 Mixer", SND_SOC_NOPM, 0, 0,
		mmul8_mixer_controls, ARRAY_SIZE(mmul8_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia9 Mixer", SND_SOC_NOPM, 0, 0,
		mmul9_mixer_controls, ARRAY_SIZE(mmul9_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia10 Mixer", SND_SOC_NOPM, 0, 0,
		mmul10_mixer_controls, ARRAY_SIZE(mmul10_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia16 Mixer", SND_SOC_NOPM, 0, 0,
		mmul16_mixer_controls, ARRAY_SIZE(mmul16_mixer_controls)),
	SND_SOC_DAPM_MIXER("MultiMedia17 Mixer", SND_SOC_NOPM, 0, 0,
		mmul17_mixer_controls, ARRAY_SIZE(mmul17_mixer_controls)),
};

static const struct snd_soc_dapm_route intercon[] = {
	Q6ROUTING_RX_DAPM_ROUTE("HDMI Mixer", "HDMI_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("DISPLAY_PORT_RX Audio Mixer",
				"DISPLAY_PORT_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_0_RX Audio Mixer", "SLIMBUS_0_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_1_RX Audio Mixer", "SLIMBUS_1_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_2_RX Audio Mixer", "SLIMBUS_2_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_3_RX Audio Mixer", "SLIMBUS_3_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_4_RX Audio Mixer", "SLIMBUS_4_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_5_RX Audio Mixer", "SLIMBUS_5_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_6_RX Audio Mixer", "SLIMBUS_6_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SLIMBUS_7_RX Audio Mixer", "SLIMBUS_7_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_MI2S_RX Audio Mixer", "QUAT_MI2S_RX"),
	Q6ROUTING_OFFLOAD_ROUTE(QUAT_MI2S, 11),
	Q6ROUTING_OFFLOAD_ROUTE(QUAT_MI2S, 12),
	Q6ROUTING_OFFLOAD_ROUTE(QUAT_MI2S, 13),
	Q6ROUTING_OFFLOAD_ROUTE(QUAT_MI2S, 14),
	Q6ROUTING_OFFLOAD_ROUTE(QUAT_MI2S, 15),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_MI2S_RX Audio Mixer", "QUIN_MI2S_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_MI2S_RX Audio Mixer", "TERT_MI2S_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_MI2S_RX Audio Mixer", "SEC_MI2S_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("PRI_MI2S_RX Audio Mixer", "PRI_MI2S_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_0 Audio Mixer",
				"PRIMARY_TDM_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_1 Audio Mixer",
				"PRIMARY_TDM_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_2 Audio Mixer",
				"PRIMARY_TDM_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_3 Audio Mixer",
				"PRIMARY_TDM_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_4 Audio Mixer",
				"PRIMARY_TDM_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_5 Audio Mixer",
				"PRIMARY_TDM_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_6 Audio Mixer",
				"PRIMARY_TDM_RX_6"),
	Q6ROUTING_RX_DAPM_ROUTE("PRIMARY_TDM_RX_7 Audio Mixer",
				"PRIMARY_TDM_RX_7"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_0 Audio Mixer", "SEC_TDM_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_1 Audio Mixer", "SEC_TDM_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_2 Audio Mixer", "SEC_TDM_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_3 Audio Mixer", "SEC_TDM_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_4 Audio Mixer", "SEC_TDM_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_5 Audio Mixer", "SEC_TDM_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_6 Audio Mixer", "SEC_TDM_RX_6"),
	Q6ROUTING_RX_DAPM_ROUTE("SEC_TDM_RX_7 Audio Mixer", "SEC_TDM_RX_7"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_0 Audio Mixer", "TERT_TDM_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_1 Audio Mixer", "TERT_TDM_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_2 Audio Mixer", "TERT_TDM_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_3 Audio Mixer", "TERT_TDM_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_4 Audio Mixer", "TERT_TDM_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_5 Audio Mixer", "TERT_TDM_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_6 Audio Mixer", "TERT_TDM_RX_6"),
	Q6ROUTING_RX_DAPM_ROUTE("TERT_TDM_RX_7 Audio Mixer", "TERT_TDM_RX_7"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_0 Audio Mixer", "QUAT_TDM_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_1 Audio Mixer", "QUAT_TDM_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_2 Audio Mixer", "QUAT_TDM_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_3 Audio Mixer", "QUAT_TDM_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_4 Audio Mixer", "QUAT_TDM_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_5 Audio Mixer", "QUAT_TDM_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_6 Audio Mixer", "QUAT_TDM_RX_6"),
	Q6ROUTING_RX_DAPM_ROUTE("QUAT_TDM_RX_7 Audio Mixer", "QUAT_TDM_RX_7"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_0 Audio Mixer", "QUIN_TDM_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_1 Audio Mixer", "QUIN_TDM_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_2 Audio Mixer", "QUIN_TDM_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_3 Audio Mixer", "QUIN_TDM_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_4 Audio Mixer", "QUIN_TDM_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_5 Audio Mixer", "QUIN_TDM_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_6 Audio Mixer", "QUIN_TDM_RX_6"),
	Q6ROUTING_RX_DAPM_ROUTE("QUIN_TDM_RX_7 Audio Mixer", "QUIN_TDM_RX_7"),
	Q6ROUTING_RX_DAPM_ROUTE("WSA_CODEC_DMA_RX_0 Audio Mixer", "WSA_CODEC_DMA_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("WSA_CODEC_DMA_RX_1 Audio Mixer", "WSA_CODEC_DMA_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_0 Audio Mixer", "RX_CODEC_DMA_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_1 Audio Mixer", "RX_CODEC_DMA_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_2 Audio Mixer", "RX_CODEC_DMA_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_3 Audio Mixer", "RX_CODEC_DMA_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_4 Audio Mixer", "RX_CODEC_DMA_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_5 Audio Mixer", "RX_CODEC_DMA_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_6 Audio Mixer", "RX_CODEC_DMA_RX_6"),
	Q6ROUTING_RX_DAPM_ROUTE("RX_CODEC_DMA_RX_7 Audio Mixer", "RX_CODEC_DMA_RX_7"),
	Q6ROUTING_RX_DAPM_ROUTE("USB_RX Audio Mixer", "USB_RX"),
	Q6ROUTING_RX_DAPM_ROUTE("AFE_PCM_RX Audio Mixer", "AFE_PCM_RX"),
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	{"Incall_Music Audio Mixer", "MultiMedia1", "MM_DL1"},
	{"Incall_Music Audio Mixer", "MultiMedia2", "MM_DL2"},
	{"Incall_Music Audio Mixer", "MultiMedia5", "MM_DL5"},
	{"Incall_Music Audio Mixer", "MultiMedia9", "MM_DL9"},
	{"VOICE_PLAYBACK_TX", NULL, "Incall_Music Audio Mixer"},
	{"Incall_Music_2 Audio Mixer", "MultiMedia1", "MM_DL1"},
	{"Incall_Music_2 Audio Mixer", "MultiMedia2", "MM_DL2"},
	{"Incall_Music_2 Audio Mixer", "MultiMedia5", "MM_DL5"},
	{"Incall_Music_2 Audio Mixer", "MultiMedia9", "MM_DL9"},
	{"VOICE2_PLAYBACK_TX", NULL, "Incall_Music_2 Audio Mixer"},
#endif
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_0 Audio Mixer", "LPI_MI2S_RX_0"),
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_1 Audio Mixer", "LPI_MI2S_RX_1"),
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_2 Audio Mixer", "LPI_MI2S_RX_2"),
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_3 Audio Mixer", "LPI_MI2S_RX_3"),
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_4 Audio Mixer", "LPI_MI2S_RX_4"),
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_5 Audio Mixer", "LPI_MI2S_RX_5"),
	Q6ROUTING_RX_DAPM_ROUTE("LPI_MI2S_RX_6 Audio Mixer", "LPI_MI2S_RX_6"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia1 Mixer"),
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	{"MultiMedia1 Mixer", "VOC_REC_UL", "INCALL_RECORD_TX"},
	{"MultiMedia1 Mixer", "VOC_REC_DL", "INCALL_RECORD_RX"},
#endif
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia2 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia3 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia4 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia5 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia6 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia7 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia8 Mixer"),
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	{"MultiMedia8 Mixer", "VOC_REC_UL", "INCALL_RECORD_TX"},
	{"MultiMedia8 Mixer", "VOC_REC_DL", "INCALL_RECORD_RX"},
#endif
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia9 Mixer"),
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	{"MultiMedia9 Mixer", "VOC_REC_UL", "INCALL_RECORD_TX"},
	{"MultiMedia9 Mixer", "VOC_REC_DL", "INCALL_RECORD_RX"},
#endif
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia10 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia16 Mixer"),
	Q6ROUTING_TX_DAPM_ROUTE("MultiMedia17 Mixer"),
#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
	{"MultiMedia17 Mixer", "VOC_REC_UL", "INCALL_RECORD_TX"},
	{"MultiMedia17 Mixer", "VOC_REC_DL", "INCALL_RECORD_RX"},
#endif

	{"MM_UL1", NULL, "MultiMedia1 Mixer"},
	{"MM_UL2", NULL, "MultiMedia2 Mixer"},
	{"MM_UL3", NULL, "MultiMedia3 Mixer"},
	{"MM_UL4", NULL, "MultiMedia4 Mixer"},
	{"MM_UL5", NULL, "MultiMedia5 Mixer"},
	{"MM_UL6", NULL, "MultiMedia6 Mixer"},
	{"MM_UL7", NULL, "MultiMedia7 Mixer"},
	{"MM_UL8", NULL, "MultiMedia8 Mixer"},
	{"MM_UL9", NULL, "MultiMedia9 Mixer"},
	{"MM_UL10", NULL, "MultiMedia10 Mixer"},
	{"MM_UL16", NULL, "MultiMedia16 Mixer"},
	{"MM_UL17", NULL, "MultiMedia17 Mixer"},

	Q6ROUTING_OFFLOAD_ROUTE(DISPLAY_PORT, 11),
	Q6ROUTING_OFFLOAD_ROUTE(DISPLAY_PORT, 12),
	Q6ROUTING_OFFLOAD_ROUTE(DISPLAY_PORT, 13),
	Q6ROUTING_OFFLOAD_ROUTE(DISPLAY_PORT, 14),
	Q6ROUTING_OFFLOAD_ROUTE(DISPLAY_PORT, 15),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_0, 11),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_0, 12),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_0, 13),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_0, 14),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_0, 15),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_2, 11),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_2, 12),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_2, 13),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_2, 14),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_2, 15),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_5, 11),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_5, 12),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_5, 13),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_5, 14),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_5, 15),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_6, 11),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_6, 12),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_6, 13),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_6, 14),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_6, 15),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_7, 11),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_7, 12),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_7, 13),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_7, 14),
	Q6ROUTING_OFFLOAD_ROUTE(SLIMBUS_7, 15),
	Q6ROUTING_OFFLOAD_ROUTE(USB, 11),
	Q6ROUTING_OFFLOAD_ROUTE(USB, 12),
	Q6ROUTING_OFFLOAD_ROUTE(USB, 13),
	Q6ROUTING_OFFLOAD_ROUTE(USB, 14),
	Q6ROUTING_OFFLOAD_ROUTE(USB, 15),
	Q6ROUTING_OFFLOAD_ROUTE(AFE_PCM, 11),
	Q6ROUTING_OFFLOAD_ROUTE(AFE_PCM, 12),
	Q6ROUTING_OFFLOAD_ROUTE(AFE_PCM, 13),
	Q6ROUTING_OFFLOAD_ROUTE(AFE_PCM, 14),
	Q6ROUTING_OFFLOAD_ROUTE(AFE_PCM, 15),
};

enum {
	Q6ROUTING_HOSTLESS_ULTRASOUND = 0,
	Q6ROUTING_HOSTLESS_SLIM7 = 1,
	Q6ROUTING_HOSTLESS_SLIM0 = 2,
};

static const struct snd_soc_dapm_route elliptic_rx_route =
	{ "QUAT_MI2S_RX Audio Mixer", "Ultrasound", Q6ELLIPTIC_RX_LINK };

static const struct snd_kcontrol_new a2dp_abr_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new hfp_slim7_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new sco_slim7_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new slim0_dl_hl_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new slim6_dl_hl_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new quat_dl_hl_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new pcm_rx_dl_hl_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new usb_dl_hl_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget guacamole_hostless_widgets[] = {
	SND_SOC_DAPM_SWITCH("A2DP_SLIM7_UL_HL", SND_SOC_NOPM, 0, 0, &a2dp_abr_switch),
	SND_SOC_DAPM_SWITCH("HFP_SLIM7_UL_HL", SND_SOC_NOPM, 0, 0, &hfp_slim7_switch),
	SND_SOC_DAPM_SWITCH("SCO_SLIM7_DL_HL", SND_SOC_NOPM, 0, 0, &sco_slim7_switch),
	SND_SOC_DAPM_SWITCH("SLIMBUS_DL_HL", SND_SOC_NOPM, 0, 0, &slim0_dl_hl_switch),
	SND_SOC_DAPM_SWITCH("SLIMBUS6_DL_HL", SND_SOC_NOPM, 0, 0, &slim6_dl_hl_switch),
	SND_SOC_DAPM_SWITCH("QUAT_MI2S_RX_DL_HL", SND_SOC_NOPM, 0, 0, &quat_dl_hl_switch),
	SND_SOC_DAPM_SWITCH("PCM_RX_DL_HL", SND_SOC_NOPM, 0, 0, &pcm_rx_dl_hl_switch),
	SND_SOC_DAPM_SWITCH("USB_DL_HL", SND_SOC_NOPM, 0, 0, &usb_dl_hl_switch),
};

static const struct snd_soc_dapm_route guacamole_hostless_routes[] = {
	{ Q6ROUTING_BT_ABR_LINK, NULL, "A2DP_SLIM7_UL_HL" },
	{ "A2DP_SLIM7_UL_HL", "Switch", "SLIMBUS_7_TX" },
	{ Q6ROUTING_BT_ABR_LINK, NULL, "HFP_SLIM7_UL_HL" },
	{ "HFP_SLIM7_UL_HL", "Switch", "SLIMBUS_7_TX" },
	{ "SCO_SLIM7_DL_HL", "Switch", "SLIMBUS_7 Hostless Playback" },
	{ "SLIMBUS_7_RX", NULL, "SCO_SLIM7_DL_HL" },
	{ "SLIMBUS_DL_HL", "Switch", "SLIMBUS_0 Hostless Playback" },
	{ "SLIMBUS_0_RX", NULL, "SLIMBUS_DL_HL" },
	{ "SLIMBUS6_DL_HL", "Switch", "SLIMBUS_0 Hostless Playback" },
	{ "SLIMBUS_6_RX", NULL, "SLIMBUS6_DL_HL" },
	{ "QUAT_MI2S_RX_DL_HL", "Switch", "SLIMBUS_0 Hostless Playback" },
	{ "QUAT_MI2S_RX", NULL, "QUAT_MI2S_RX_DL_HL" },
	{ "PCM_RX_DL_HL", "Switch", "SLIMBUS_0 Hostless Playback" },
	{ "AFE_PCM_RX", NULL, "PCM_RX_DL_HL" },
	{ "USB_DL_HL", "Switch", "SLIMBUS_0 Hostless Playback" },
	{ "USB_RX", NULL, "USB_DL_HL" },
	{ "SLIMBUS_0 Hostless Capture", NULL, "SLIMBUS_0_TX" },
};

static const struct snd_pcm_hardware q6routing_hostless_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
	.rates = SNDRV_PCM_RATE_8000_192000,
	.rate_min = 8000,
	.rate_max = 192000,
	.channels_min = 1,
	.channels_max = 4,
	.buffer_bytes_max = 4096,
	.period_bytes_min = 64,
	.period_bytes_max = 4096,
	.periods_min = 2,
	.periods_max = 16,
};

static int q6routing_hostless_startup(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	if (dai->id == Q6ROUTING_HOSTLESS_SLIM7 || dai->id == Q6ROUTING_HOSTLESS_SLIM0)
		return snd_soc_set_runtime_hwparams(substream, &q6routing_hostless_hw);
	return 0;
}

static const struct snd_soc_dai_ops q6routing_hostless_ops = {
	.startup = q6routing_hostless_startup,
};

static struct snd_soc_dai_driver q6routing_hostless_dais[] = {
	[Q6ROUTING_HOSTLESS_ULTRASOUND] = {
		.name = "q6routing-ultrasound-rx",
		.id = Q6ROUTING_HOSTLESS_ULTRASOUND,
		.playback = {
			.stream_name = Q6ELLIPTIC_RX_LINK,
			.channels_min = 1,
			.channels_max = 1,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &q6routing_hostless_ops,
	},
	[Q6ROUTING_HOSTLESS_SLIM7] = {
		.name = "q6routing-slim7-hostless",
		.id = Q6ROUTING_HOSTLESS_SLIM7,
		.playback = {
			.stream_name = "SLIMBUS_7 Hostless Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.capture = {
			.stream_name = Q6ROUTING_BT_ABR_LINK,
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &q6routing_hostless_ops,
	},
	[Q6ROUTING_HOSTLESS_SLIM0] = {
		.name = "q6routing-slim0-hostless",
		.id = Q6ROUTING_HOSTLESS_SLIM0,
		.playback = {
			.stream_name = "SLIMBUS_0 Hostless Playback",
			.channels_min = 1,
			.channels_max = 4,
			.rates = SNDRV_PCM_RATE_8000_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
		},
		.capture = {
			.stream_name = "SLIMBUS_0 Hostless Capture",
			.channels_min = 1,
			.channels_max = 4,
			.rates = SNDRV_PCM_RATE_8000_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
		},
		.ops = &q6routing_hostless_ops,
	},
};

static int routing_hw_params(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int be_id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	struct port_data *port;

	if (rtd->dai_link->dynamic)
		return 0;
	if (be_id >= AFE_MAX_PORTS)
		return -EINVAL;

	port = &data->port_data[be_id];

	mutex_lock(&data->lock);

	port->sample_rate = params_rate(params);
	port->channels = params_channels(params);

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
	case SNDRV_PCM_FORMAT_S16_BE:
	case SNDRV_PCM_FORMAT_U16_LE:
	case SNDRV_PCM_FORMAT_U16_BE:
		port->bits_per_sample = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S24_BE:
	case SNDRV_PCM_FORMAT_U24_LE:
	case SNDRV_PCM_FORMAT_U24_BE:
	case SNDRV_PCM_FORMAT_S24_3LE:
		port->bits_per_sample = 24;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		port->bits_per_sample = 32;
		break;
	default:
		break;
	}

	mutex_unlock(&data->lock);
	return 0;
}

static int q6routing_slim7_channels_get(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->slim7_adm_channels;

	return 0;
}

static int q6routing_slim7_channels_put(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int channels = value->value.enumerated.item[0];

	if (channels >= e->items)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->slim7_adm_channels == channels)
		return 0;

	data->slim7_adm_channels = channels;
	return 1;
}

static const char * const q6routing_slim7_channel_names[] = {
	"Zero", "One", "Two",
};

static SOC_ENUM_SINGLE_EXT_DECL(q6routing_slim7_channels, q6routing_slim7_channel_names);

static int q6routing_backend_names_info(struct snd_kcontrol *ctl, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	info->count = sizeof(struct q6routing_backend_name) * ARRAY_SIZE(q6routing_legacy_ports);
	return 0;
}

static int q6routing_backend_names_get(struct snd_kcontrol *ctl, unsigned int __user *tlv,
					unsigned int size)
{
	struct q6routing_backend_name names[ARRAY_SIZE(q6routing_legacy_ports)];
	unsigned int i;

	if (size < sizeof(names))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++)
		names[i] = q6routing_legacy_ports[i].legacy;
	return copy_to_user(tlv, names, sizeof(names)) ? -EFAULT : 0;
}

static int q6routing_backend_map_info(struct snd_kcontrol *ctl, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = Q6ROUTING_LEGACY_CHANNELS + 1;
	info->value.integer.min = 0;
	info->value.integer.max = LPASS_MAX_PORT - 1;
	return 0;
}

static int q6routing_backend_map_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(ctl);
	struct msm_routing_data *data = snd_soc_component_get_drvdata(component);
	long legacy_be = value->value.integer.value[0];
	u8 channel_map[PCM_MAX_NUM_CHANNEL] = {};
	struct port_data *port;
	unsigned int i;
	int port_id = -1;

	if (legacy_be < 0 || legacy_be >= LPASS_MAX_PORT)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(q6routing_legacy_ports); i++) {
		if (legacy_be == q6routing_legacy_ports[i].legacy.id) {
			port_id = q6routing_legacy_ports[i].port_id;
			break;
		}
	}
	if (port_id < 0)
		return -EINVAL;
	for (i = 0; i < Q6ROUTING_LEGACY_CHANNELS; i++) {
		long channel = value->value.integer.value[i + 1];

		if (channel < 0 || channel > Q6ROUTING_LEGACY_CHANNEL_MAX)
			return -EINVAL;
		if (i < ARRAY_SIZE(channel_map))
			channel_map[i] = channel;
		else if (channel)
			return -EOPNOTSUPP;
	}

	guard(mutex)(&data->lock);
	port = &data->port_data[port_id];
	if (!memcmp(port->channel_map, channel_map, sizeof(channel_map)))
		return 0;
	memcpy(port->channel_map, channel_map, sizeof(channel_map));
	return 1;
}

static int q6routing_ec_ref_get(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int fe_id = e->shift_l;

	if (fe_id >= Q6ASM_NUM_FRONTENDS)
		return -EINVAL;

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->ec_ref_rx[fe_id];
	return 0;
}

static int q6routing_ec_ref_put(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int fe_id = e->shift_l;
	unsigned int item = value->value.enumerated.item[0];

	if (fe_id >= Q6ASM_NUM_FRONTENDS || item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->ec_ref_rx[fe_id] == item)
		return 0;

	data->ec_ref_rx[fe_id] = item;
	return 1;
}

static const char * const q6routing_ec_ref_ch_names[] = {
	"Zero", "One", "Two", "Three", "Four", "Five", "Six", "Seven", "Eight",
};

static const char * const q6routing_ec_ref_fmt_names[] = {
	"0", "S16_LE", "S24_LE",
};

static const char * const q6routing_ec_ref_rate_names[] = {
	"0", "8000", "16000", "32000", "44100", "48000", "96000", "192000", "384000",
};

static SOC_ENUM_SINGLE_DECL(q6routing_ec_ref_ch_enum, SND_SOC_NOPM,
			    Q6ROUTING_EC_REF_CHANNELS, q6routing_ec_ref_ch_names);
static SOC_ENUM_SINGLE_DECL(q6routing_ec_ref_fmt_enum, SND_SOC_NOPM,
			    Q6ROUTING_EC_REF_FORMAT, q6routing_ec_ref_fmt_names);
static SOC_ENUM_SINGLE_DECL(q6routing_ec_ref_rate_enum, SND_SOC_NOPM,
			    Q6ROUTING_EC_REF_RATE, q6routing_ec_ref_rate_names);

static int q6routing_ec_ref_param_get(struct snd_kcontrol *control,
				      struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;

	if (idx >= ARRAY_SIZE(data->ec_ref_params))
		return -EINVAL;

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->ec_ref_params[idx];
	return 0;
}

static int q6routing_ec_ref_param_put(struct snd_kcontrol *control,
				      struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;
	unsigned int item = value->value.enumerated.item[0];

	if (idx >= ARRAY_SIZE(data->ec_ref_params) || item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->ec_ref_params[idx] == item)
		return 0;

	data->ec_ref_params[idx] = item;
	return 1;
}

#define Q6ROUTING_EC_REF_ENUM(num) \
	static SOC_ENUM_SINGLE_DECL(q6routing_ec_ref_ul##num##_enum, SND_SOC_NOPM, \
				    MSM_FRONTEND_DAI_MULTIMEDIA##num, q6routing_ec_ref_names)

Q6ROUTING_EC_REF_ENUM(1);
Q6ROUTING_EC_REF_ENUM(2);
Q6ROUTING_EC_REF_ENUM(3);
Q6ROUTING_EC_REF_ENUM(4);
Q6ROUTING_EC_REF_ENUM(5);
Q6ROUTING_EC_REF_ENUM(6);
Q6ROUTING_EC_REF_ENUM(8);
Q6ROUTING_EC_REF_ENUM(9);
Q6ROUTING_EC_REF_ENUM(10);
Q6ROUTING_EC_REF_ENUM(16);
Q6ROUTING_EC_REF_ENUM(17);

#define Q6ROUTING_EC_REF_CTL(num) \
	SOC_ENUM_EXT("AUDIO_REF_EC_UL" #num " MUX", q6routing_ec_ref_ul##num##_enum, \
		     q6routing_ec_ref_get, q6routing_ec_ref_put)

static const char * const q6routing_chmixer_enable_names[] = {
	"Disable", "Enable",
};

static SOC_ENUM_SINGLE_EXT_DECL(q6routing_chmixer_enable_enum,
				q6routing_chmixer_enable_names);

static int q6routing_chmixer_enable_get(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->ch_mixer.enable;
	return 0;
}

static int q6routing_chmixer_enable_put(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int item = value->value.enumerated.item[0];
	bool enable;

	if (item > 1)
		return -EINVAL;

	enable = item != 0;
	guard(mutex)(&data->lock);
	if (data->ch_mixer.enable == enable)
		return 0;
	data->ch_mixer.enable = enable;
	return 1;
}

static int q6routing_chmixer_rule_get(struct snd_kcontrol *control,
				      struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);

	guard(mutex)(&data->lock);
	value->value.integer.value[0] = data->ch_mixer.rule;
	return 0;
}

static int q6routing_chmixer_rule_put(struct snd_kcontrol *control,
				      struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	long rule = value->value.integer.value[0];

	if (rule < 0 || rule > Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->ch_mixer.rule == rule)
		return 0;
	data->ch_mixer.rule = rule;
	return 1;
}

static int q6routing_chmixer_channels_get(struct snd_kcontrol *control,
					  struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);

	guard(mutex)(&data->lock);
	value->value.integer.value[0] = data->ch_mixer.output_channels;
	return 0;
}

static int q6routing_chmixer_channels_put(struct snd_kcontrol *control,
					  struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	long ch = value->value.integer.value[0];

	if (ch < 0 || ch > Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->ch_mixer.output_channels == ch)
		return 0;
	data->ch_mixer.output_channels = ch;
	return 1;
}

static int q6routing_chmixer_input_get(struct snd_kcontrol *control,
				       struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;

	if (idx >= Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->ch_mixer_input_be[idx];
	return 0;
}

static int q6routing_chmixer_input_put(struct snd_kcontrol *control,
				       struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;
	unsigned int item = value->value.enumerated.item[0];

	if (idx >= Q6ADM_CHMIXER_MAX_CHANNELS || item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->ch_mixer_input_be[idx] == item)
		return 0;
	data->ch_mixer_input_be[idx] = item;
	return 1;
}

static int q6routing_chmixer_weight_info(struct snd_kcontrol *control,
					 struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = Q6ADM_CHMIXER_MAX_CHANNELS;
	info->value.integer.min = 0;
	info->value.integer.max = Q6ADM_CHMIXER_WEIGHT_0_DB;
	return 0;
}

static int q6routing_chmixer_weight_get(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int out_ch = control->private_value;
	unsigned int i;

	if (out_ch >= Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	guard(mutex)(&data->lock);
	for (i = 0; i < Q6ADM_CHMIXER_MAX_CHANNELS; i++)
		value->value.integer.value[i] = data->ch_mixer.weights[out_ch][i];
	return 0;
}

static int q6routing_chmixer_weight_put(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int out_ch = control->private_value;
	bool changed = false;
	unsigned int i;

	if (out_ch >= Q6ADM_CHMIXER_MAX_CHANNELS)
		return -EINVAL;

	for (i = 0; i < Q6ADM_CHMIXER_MAX_CHANNELS; i++) {
		long w = value->value.integer.value[i];

		if (w < 0 || w > Q6ADM_CHMIXER_WEIGHT_0_DB)
			return -EINVAL;
	}

	guard(mutex)(&data->lock);
	for (i = 0; i < Q6ADM_CHMIXER_MAX_CHANNELS; i++) {
		u16 w = value->value.integer.value[i];

		if (data->ch_mixer.weights[out_ch][i] != w) {
			data->ch_mixer.weights[out_ch][i] = w;
			changed = true;
		}
	}
	return changed;
}

static const struct soc_enum q6routing_mm1_ch_enums[] = {
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 0, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 1, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 2, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 3, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 4, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 5, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 6, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 7, ARRAY_SIZE(q6routing_chmixer_input_names),
			q6routing_chmixer_input_names),
};

#define Q6ROUTING_MM1_CH_CTL(n) \
	SOC_ENUM_EXT("MultiMedia1 Channel" #n, q6routing_mm1_ch_enums[(n) - 1], \
		     q6routing_chmixer_input_get, q6routing_chmixer_input_put)

#define Q6ROUTING_MM1_WEIGHT_CTL(n) { \
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, \
	.name = "MultiMedia1 Output Channel" #n, \
	.info = q6routing_chmixer_weight_info, \
	.get = q6routing_chmixer_weight_get, \
	.put = q6routing_chmixer_weight_put, \
	.private_value = (n) - 1, \
}

static int q6routing_hifi_filter_get(struct snd_kcontrol *control,
				     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);

	guard(mutex)(&data->lock);
	value->value.integer.value[0] = data->hifi_filter;
	return 0;
}

static int q6routing_hifi_filter_put(struct snd_kcontrol *control,
				     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	long enable = value->value.integer.value[0];

	if (enable < 0 || enable > 1)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->hifi_filter == (bool)enable)
		return 0;
	data->hifi_filter = enable;
	return 1;
}

static const struct {
	int rx_port;
	int tx_port;
} q6routing_port_mixers[] = {
	{ SLIMBUS_0_RX, SLIMBUS_0_TX },
	{ SLIMBUS_0_RX, SLIMBUS_7_TX },
	{ SLIMBUS_0_RX, SLIMBUS_8_TX },
	{ SLIMBUS_6_RX, SLIMBUS_0_TX },
	{ SLIMBUS_6_RX, SLIMBUS_1_TX },
	{ SLIMBUS_6_RX, SLIMBUS_8_TX },
	{ USB_RX, USB_TX },
};

static int q6routing_port_mixer_get(struct snd_kcontrol *control,
				    struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int idx = control->private_value;

	if (idx >= ARRAY_SIZE(q6routing_port_mixers))
		return -EINVAL;

	guard(mutex)(&data->lock);
	value->value.integer.value[0] = test_bit(idx, &data->port_mixer_state);
	return 0;
}

static int q6routing_port_mixer_put(struct snd_kcontrol *control,
				    struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int idx = control->private_value;
	long enable = value->value.integer.value[0];
	int instance_id_supported = 0;
	int ret;

	if (idx >= ARRAY_SIZE(q6routing_port_mixers) || enable < 0 || enable > 1)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (test_bit(idx, &data->port_mixer_state) == (bool)enable)
		return 0;

	if (data->vi_afe) {
		instance_id_supported = q6adm_get_instance_id_support(component->dev->parent);
		if (instance_id_supported < 0)
			instance_id_supported = 0;
		ret = q6afe_loopback(data->vi_afe,
				     q6routing_port_mixers[idx].rx_port,
				     q6routing_port_mixers[idx].tx_port,
				     enable, instance_id_supported);
		if (ret)
			return ret;
	}

	if (enable)
		set_bit(idx, &data->port_mixer_state);
	else
		clear_bit(idx, &data->port_mixer_state);
	return 1;
}

static const struct snd_kcontrol_new q6routing_guacamole_controls[] = {
	SOC_ENUM_EXT("SLIM7_RX ADM Channels", q6routing_slim7_channels,
		     q6routing_slim7_channels_get, q6routing_slim7_channels_put),
	SOC_ENUM_EXT("EC Reference Channels", q6routing_ec_ref_ch_enum,
		     q6routing_ec_ref_param_get, q6routing_ec_ref_param_put),
	SOC_ENUM_EXT("EC Reference Bit Format", q6routing_ec_ref_fmt_enum,
		     q6routing_ec_ref_param_get, q6routing_ec_ref_param_put),
	SOC_ENUM_EXT("EC Reference SampleRate", q6routing_ec_ref_rate_enum,
		     q6routing_ec_ref_param_get, q6routing_ec_ref_param_put),
	Q6ROUTING_EC_REF_CTL(1),
	Q6ROUTING_EC_REF_CTL(2),
	Q6ROUTING_EC_REF_CTL(3),
	Q6ROUTING_EC_REF_CTL(4),
	Q6ROUTING_EC_REF_CTL(5),
	Q6ROUTING_EC_REF_CTL(6),
	Q6ROUTING_EC_REF_CTL(8),
	Q6ROUTING_EC_REF_CTL(9),
	Q6ROUTING_EC_REF_CTL(10),
	Q6ROUTING_EC_REF_CTL(16),
	Q6ROUTING_EC_REF_CTL(17),
	SOC_ENUM_EXT("MultiMedia1 Channel Mixer", q6routing_chmixer_enable_enum,
		     q6routing_chmixer_enable_get, q6routing_chmixer_enable_put),
	SOC_SINGLE_EXT("MultiMedia1 Channel Rule", SND_SOC_NOPM, 0,
		       Q6ADM_CHMIXER_MAX_CHANNELS, 0,
		       q6routing_chmixer_rule_get, q6routing_chmixer_rule_put),
	SOC_SINGLE_EXT("MultiMedia1 Channels", SND_SOC_NOPM, 0,
		       Q6ADM_CHMIXER_MAX_CHANNELS, 0,
		       q6routing_chmixer_channels_get, q6routing_chmixer_channels_put),
	Q6ROUTING_MM1_CH_CTL(1),
	Q6ROUTING_MM1_CH_CTL(2),
	Q6ROUTING_MM1_CH_CTL(3),
	Q6ROUTING_MM1_CH_CTL(4),
	Q6ROUTING_MM1_CH_CTL(5),
	Q6ROUTING_MM1_CH_CTL(6),
	Q6ROUTING_MM1_CH_CTL(7),
	Q6ROUTING_MM1_CH_CTL(8),
	Q6ROUTING_MM1_WEIGHT_CTL(1),
	Q6ROUTING_MM1_WEIGHT_CTL(2),
	Q6ROUTING_MM1_WEIGHT_CTL(3),
	Q6ROUTING_MM1_WEIGHT_CTL(4),
	Q6ROUTING_MM1_WEIGHT_CTL(5),
	Q6ROUTING_MM1_WEIGHT_CTL(6),
	Q6ROUTING_MM1_WEIGHT_CTL(7),
	Q6ROUTING_MM1_WEIGHT_CTL(8),
	SOC_SINGLE_EXT("HiFi Filter", SND_SOC_NOPM, 0, 1, 0,
		       q6routing_hifi_filter_get, q6routing_hifi_filter_put),
	SOC_SINGLE_BOOL_EXT("SLIMBUS_0_RX Port Mixer SLIM_0_TX", 0,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	SOC_SINGLE_BOOL_EXT("SLIMBUS_0_RX Port Mixer SLIM_7_TX", 1,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	SOC_SINGLE_BOOL_EXT("SLIMBUS_0_RX Port Mixer SLIM_8_TX", 2,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	SOC_SINGLE_BOOL_EXT("SLIMBUS_6_RX Port Mixer SLIM_0_TX", 3,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	SOC_SINGLE_BOOL_EXT("SLIMBUS_6_RX Port Mixer SLIM_1_TX", 4,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	SOC_SINGLE_BOOL_EXT("SLIMBUS_6_RX Port Mixer SLIM_8_TX", 5,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	SOC_SINGLE_BOOL_EXT("USB_AUDIO_RX Port Mixer USB_AUDIO_TX", 6,
			    q6routing_port_mixer_get, q6routing_port_mixer_put),
	{
		.name = "Backend DAI Name Table",
		.iface = SNDRV_CTL_ELEM_IFACE_CARD,
		.access = SNDRV_CTL_ELEM_ACCESS_TLV_READ | SNDRV_CTL_ELEM_ACCESS_TLV_CALLBACK,
		.info = q6routing_backend_names_info,
		.tlv.c = snd_soc_bytes_tlv_callback,
		.private_value = (unsigned long)&(struct soc_bytes_ext) {
			.max = sizeof(struct q6routing_backend_name) * ARRAY_SIZE(q6routing_legacy_ports),
			.get = q6routing_backend_names_get,
		},
	},
	{
		.name = "Backend Device Channel Map",
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.access = SNDRV_CTL_ELEM_ACCESS_WRITE,
		.info = q6routing_backend_map_info,
		.put = q6routing_backend_map_put,
	},
};

static int q6routing_vi_feedback_get(struct snd_kcontrol *control,
				     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->vi_feedback;
	return 0;
}

static int q6routing_vi_feedback_put(struct snd_kcontrol *control,
				     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(control);
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	unsigned int item = value->value.enumerated.item[0];
	int instance_id_supported = 0;
	bool changed;
	int ret;

	if (item > Q6ROUTING_VI_QUAT_TX)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (item == Q6ROUTING_VI_QUAT_TX) {
		instance_id_supported = q6adm_get_instance_id_support(component->dev->parent);
		if (instance_id_supported < 0)
			return instance_id_supported;
	}
	ret = q6afe_set_quat_vi_feedback(data->vi_afe, item == Q6ROUTING_VI_QUAT_TX,
				       instance_id_supported);
	if (ret)
		return ret;

	changed = data->vi_feedback != item;
	data->vi_feedback = item;
	return changed;
}

static const char * const q6routing_vi_feedback_names[] = {
	[Q6ROUTING_VI_ZERO] = "ZERO",
	[Q6ROUTING_VI_QUAT_TX] = "QUAT_MI2S_TX",
};

static SOC_ENUM_SINGLE_EXT_DECL(q6routing_vi_feedback, q6routing_vi_feedback_names);

static const struct snd_kcontrol_new q6routing_vi_feedback_control =
	SOC_ENUM_EXT("QUAT_MI2S_RX_VI_FB_MUX", q6routing_vi_feedback,
		     q6routing_vi_feedback_get, q6routing_vi_feedback_put);

static int q6routing_add_vi_feedback(struct snd_soc_component *component)
{
	struct msm_routing_data *data = dev_get_drvdata(component->dev);
	struct device *rx_afe = NULL, *tx_afe = NULL;
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai *cpu;

	data->vi_feedback = Q6ROUTING_VI_ZERO;
	for_each_card_rtds(component->card, rtd) {
		if (!rtd->dai_link->no_pcm)
			continue;
		cpu = snd_soc_rtd_to_cpu(rtd, 0);
		if (cpu->id == QUATERNARY_MI2S_RX)
			rx_afe = cpu->dev->parent;
		if (cpu->id == QUATERNARY_MI2S_TX)
			tx_afe = cpu->dev->parent;
	}
	if (!rx_afe || rx_afe != tx_afe)
		return 0;

	data->vi_afe = tx_afe;
	return snd_soc_add_component_controls(component, &q6routing_vi_feedback_control, 1);
}

static bool q6routing_is_guacamole(struct snd_soc_component *component)
{
	return of_device_is_compatible(component->card->dev->of_node,
				       "oneplus,guacamole-sndcard");
}

static int q6routing_fixup_controls(struct snd_soc_component *component)
{
	struct snd_card *card = component->card->snd_card;
	struct snd_ctl_elem_id native = { .iface = SNDRV_CTL_ELEM_IFACE_MIXER };
	struct snd_ctl_elem_id legacy = { .iface = SNDRV_CTL_ELEM_IFACE_MIXER };
	int i, ret;

	if (!q6routing_is_guacamole(component))
		return 0;

	/* Keep a single DAPM connection while restoring the Android control name. */
	for (i = 1; i <= Q6ASM_NUM_FRONTENDS; i++) {
		snprintf(native.name, sizeof(native.name), "MultiMedia%d Mixer SLIMBUS_0_TX", i);
		snprintf(legacy.name, sizeof(legacy.name), "MultiMedia%d Mixer SLIM_0_TX", i);
		ret = snd_ctl_rename_id(card, &native, &legacy);
		if (ret && ret != -ENOENT)
			return ret;

		snprintf(native.name, sizeof(native.name), "MultiMedia%d Mixer SLIMBUS_1_TX", i);
		snprintf(legacy.name, sizeof(legacy.name), "MultiMedia%d Mixer SLIM_1_TX", i);
		ret = snd_ctl_rename_id(card, &native, &legacy);
		if (ret && ret != -ENOENT)
			return ret;

		snprintf(native.name, sizeof(native.name), "USB_RX Audio Mixer MultiMedia%d", i);
		snprintf(legacy.name, sizeof(legacy.name), "USB_AUDIO_RX Audio Mixer MultiMedia%d", i);
		ret = snd_ctl_rename_id(card, &native, &legacy);
		if (ret && ret != -ENOENT)
			return ret;

		snprintf(native.name, sizeof(native.name), "DISPLAY_PORT_RX Audio Mixer MultiMedia%d", i);
		snprintf(legacy.name, sizeof(legacy.name), "DISPLAY_PORT Mixer MultiMedia%d", i);
		ret = snd_ctl_rename_id(card, &native, &legacy);
		if (ret && ret != -ENOENT)
			return ret;
	}

	return 0;
}

static int q6routing_get_instance_id_support(struct snd_kcontrol *kcontrol,
					     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	int ret;

	ret = q6adm_get_instance_id_support(component->dev->parent);
	if (ret < 0)
		return ret;
	value->value.integer.value[0] = ret;
	return 0;
}

static int q6routing_put_instance_id_support(struct snd_kcontrol *kcontrol,
					     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	bool enabled = value->value.integer.value[0];
	int ret;

	ret = q6adm_set_instance_id_support(component->dev->parent, enabled);
	if (ret >= 0 && IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC))
		q6elliptic_set_instance_id_support(enabled);
	return ret;
}

static const struct snd_kcontrol_new q6routing_instance_id_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Instance ID Support",
	.info = snd_ctl_boolean_mono_info,
	.get = q6routing_get_instance_id_support,
	.put = q6routing_put_instance_id_support,
};

static int msm_routing_probe(struct snd_soc_component *c)
{
	struct msm_routing_data *data = dev_get_drvdata(c->dev);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(c);
	int stream_type, i, ret;

	for (stream_type = 0; stream_type <= SNDRV_PCM_STREAM_LAST; stream_type++)
		for (i = 0; i < Q6ASM_NUM_FRONTENDS; i++)
			bitmap_zero(data->sessions[stream_type][i].ports, AFE_MAX_PORTS);

	if (q6routing_is_guacamole(c)) {
		ret = snd_soc_add_component_controls(c, q6routing_guacamole_controls,
						     ARRAY_SIZE(q6routing_guacamole_controls));
		if (ret)
			return ret;
		ret = q6routing_add_vi_feedback(c);
		if (ret)
			return ret;
		ret = snd_soc_dapm_new_controls(dapm, guacamole_hostless_widgets,
						ARRAY_SIZE(guacamole_hostless_widgets));
		if (ret)
			return ret;
		ret = snd_soc_dapm_add_routes(dapm, guacamole_hostless_routes,
					      ARRAY_SIZE(guacamole_hostless_routes));
		if (ret)
			return ret;
		if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC)) {
			ret = snd_soc_dapm_add_routes(snd_soc_component_to_dapm(c),
						      &elliptic_rx_route, 1);
			if (ret)
				return ret;
			ret = q6elliptic_add_controls(c);
			if (ret)
				return ret;
		}
	}
	if (oneplus_sm8150_machine())
		return snd_soc_add_component_controls(c, &q6routing_instance_id_control, 1);

	return 0;
}

static unsigned int q6routing_reg_read(struct snd_soc_component *component,
				       unsigned int reg)
{
	/* default value */
	return 0;
}

static int q6routing_reg_write(struct snd_soc_component *component,
			       unsigned int reg, unsigned int val)
{
	/* dummy */
	return 0;
}

static const struct snd_soc_component_driver msm_soc_routing_component = {
	.probe = msm_routing_probe,
	.probe_order = SND_SOC_COMP_ORDER_LATE,
	.fixup_controls = q6routing_fixup_controls,
	.name = Q6ROUTING_COMPONENT_NAME,
	.hw_params = routing_hw_params,
	.dapm_widgets = msm_qdsp6_widgets,
	.num_dapm_widgets = ARRAY_SIZE(msm_qdsp6_widgets),
	.dapm_routes = intercon,
	.num_dapm_routes = ARRAY_SIZE(intercon),
	.read = q6routing_reg_read,
	.write = q6routing_reg_write,
};

static int q6pcm_routing_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	routing_data = kzalloc_obj(*routing_data);
	if (!routing_data)
		return -ENOMEM;

	routing_data->dev = dev;
	routing_data->ch_mixer.rule = 2;
	routing_data->ch_mixer.output_channels = 1;

	mutex_init(&routing_data->lock);
	mutex_init(&routing_data->mixer_lock);
	dev_set_drvdata(dev, routing_data);

	if (oneplus_sm8150_machine())
		return devm_snd_soc_register_component(dev, &msm_soc_routing_component,
						      q6routing_hostless_dais,
						      ARRAY_SIZE(q6routing_hostless_dais));
	return devm_snd_soc_register_component(dev, &msm_soc_routing_component,
					  NULL, 0);
}

static void q6pcm_routing_remove(struct platform_device *pdev)
{
	kfree(routing_data);
	routing_data = NULL;
}

#ifdef CONFIG_OF
static const struct of_device_id q6pcm_routing_device_id[2] = {
	{ .compatible = "qcom,q6adm-routing" },
};
MODULE_DEVICE_TABLE(of, q6pcm_routing_device_id);
#endif

static struct platform_driver q6pcm_routing_platform_driver = {
	.driver = {
		.name = "q6routing",
		.of_match_table = of_match_ptr(q6pcm_routing_device_id),
	},
	.probe = q6pcm_routing_probe,
	.remove = q6pcm_routing_remove,
};
module_platform_driver(q6pcm_routing_platform_driver);

MODULE_DESCRIPTION("Q6 Routing platform");
MODULE_LICENSE("GPL v2");
