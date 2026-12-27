/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Mechanically generated from xpu_spmi_whitelist.json
 * Whitelist SHA-256 prefix: bc544643c7a2d972
 * Do not hand-edit MMIO or SPMI offsets; regenerate from whitelist.
 */

#ifndef __QCOM_SM8150_HW_AUDIT_TABLES_H__
#define __QCOM_SM8150_HW_AUDIT_TABLES_H__

#include <linux/types.h>

/* Plane 1: AOSS, PDC_GLOBAL, APPS_RSC, SPMI PMIC Arbiter v5 */
#define SM8150_AUDIT_AOSS_S15_BASE		0x0c3f0000UL
#define SM8150_AUDIT_AOSS_S15_SIZE		0x1000U
#define SM8150_AUDIT_AOSS_PTR_OFF		0x0004U
#define SM8150_AUDIT_AOSS_CMDDB_PA_OFF		0x000cU
#define SM8150_AUDIT_AOSS_CMDDB_SZ_OFF		0x0010U
#define SM8150_AUDIT_AOSS_MAGIC_OFF		0x0040U
#define SM8150_AUDIT_AOSS_CNT_OFF		0x0044U
#define SM8150_AUDIT_AOSS_REC_BASE		0x0048U
#define SM8150_AUDIT_AOSS_REC_STRIDE		0x0020U
#define SM8150_AUDIT_AOSS_REC_COUNT		3U

#define SM8150_AUDIT_PDC_GLOBAL_BASE		0x0b2e0000UL
#define SM8150_AUDIT_PDC_GLOBAL_SIZE		0x1000U
#define SM8150_AUDIT_PDC_GLOB_ACTIVE_OFF	0x0300U
#define SM8150_AUDIT_PDC_GLOB_QDSS_OFF		0x0340U

#define SM8150_AUDIT_RSC_GLOB_BASE		0x18200000UL
#define SM8150_AUDIT_RSC_GLOB_SIZE		0x1000U
#define SM8150_AUDIT_RSC_DRV_ID_OFF		0x0000U
#define SM8150_AUDIT_RSC_SOLVER_CFG_OFF		0x0004U
#define SM8150_AUDIT_RSC_PRNT_CHLD_OFF		0x000cU

#define SM8150_AUDIT_RSC_DRV2_BASE		0x18220000UL
#define SM8150_AUDIT_RSC_DRV2_SIZE		0x10000U
#define SM8150_AUDIT_RSC_CTL_HI_OFF		0x0038U
#define SM8150_AUDIT_RSC_CTL_LO_OFF		0x0040U
#define SM8150_AUDIT_RSC_TCS_BASE		0x0d00U
#define SM8150_AUDIT_RSC_TCS_STRIDE		0x02a0U
#define SM8150_AUDIT_RSC_CMD_STRIDE		0x0014U
#define SM8150_AUDIT_RSC_NUM_TCS		9U
#define SM8150_AUDIT_RSC_NUM_CMDS		16U
#define SM8150_AUDIT_RSC_IRQ_EN_OFF		0x0d00U
#define SM8150_AUDIT_RSC_IRQ_STS_OFF		0x0d04U
#define SM8150_AUDIT_RSC_WAIT_CMPL_OFF		0x0d10U
#define SM8150_AUDIT_RSC_TCS_CTRL_OFF		0x0014U
#define SM8150_AUDIT_RSC_TCS_STS_OFF		0x0018U
#define SM8150_AUDIT_RSC_TCS_CMD_EN_OFF		0x001cU
#define SM8150_AUDIT_RSC_CMD_MSGID_OFF		0x0030U
#define SM8150_AUDIT_RSC_CMD_ADDR_OFF		0x0034U
#define SM8150_AUDIT_RSC_CMD_DATA_OFF		0x0038U
#define SM8150_AUDIT_RSC_CMD_STS_OFF		0x003cU
#define SM8150_AUDIT_RSC_CMD_RESP_OFF		0x0040U

#define SM8150_AUDIT_SPMI_CORE_BASE		0x0c440000UL
#define SM8150_AUDIT_SPMI_CORE_SIZE		0x1100U
#define SM8150_AUDIT_SPMI_HW_VER_OFF		0x0000U
#define SM8150_AUDIT_SPMI_FEATURES_OFF		0x0004U
#define SM8150_AUDIT_SPMI_APID_MAP_OFF		0x0900U
#define SM8150_AUDIT_SPMI_MAX_APIDS		512U
#define SM8150_AUDIT_SPMI_OBSRVR_BASE		0x0e600000UL
#define SM8150_AUDIT_SPMI_OBSRVR_SIZE		0x10000U
#define SM8150_AUDIT_SPMI_OBSRVR_STRIDE		0x0080U
#define SM8150_AUDIT_SPMI_OBSRVR_CFG_OFF	0x0004U
#define SM8150_AUDIT_SPMI_REG_TYPE		0x04U
#define SM8150_AUDIT_SPMI_REG_SUBTYPE		0x05U
#define SM8150_AUDIT_SPMI_REG_STATUS1		0x08U
#define SM8150_AUDIT_SPMI_REG_VSET_LB		0x40U
#define SM8150_AUDIT_SPMI_REG_VSET_UB		0x41U
#define SM8150_AUDIT_SPMI_REG_VSET_VLD_LB	0x42U
#define SM8150_AUDIT_SPMI_REG_VSET_VLD_UB	0x43U
#define SM8150_AUDIT_SPMI_CLK_DIV_CTL1		0x43U
#define SM8150_AUDIT_SPMI_CLK_PC_CTL		0x44U
#define SM8150_AUDIT_SPMI_REG_MODE_CTL		0x45U
#define SM8150_AUDIT_SPMI_REG_EN_CTL		0x46U
#define SM8150_AUDIT_SPMI_REG_PD_CTL		0x48U

/* Plane 2: Sub-CC and REFGEN apertures */
#define SM8150_AUDIT_VIDEOCC_BASE		0x0ab00000UL
#define SM8150_AUDIT_VIDEOCC_SIZE		0x10000U
#define SM8150_AUDIT_CAMCC_BASE			0x0ad00000UL
#define SM8150_AUDIT_CAMCC_SIZE			0x10000U
#define SM8150_AUDIT_DISPCC_BASE		0x0af00000UL
#define SM8150_AUDIT_DISPCC_SIZE		0x10000U
#define SM8150_AUDIT_REFGEN_BASE		0x088e7000UL
#define SM8150_AUDIT_REFGEN_SIZE		0x1000U
#define SM8150_AUDIT_REFGEN_BIAS_EN_OFF		0x0008U
#define SM8150_AUDIT_REFGEN_BG_CTRL_OFF		0x0014U

/* Plane 3: apps_smmu, adreno_smmu, LLCC broadcast */
#define SM8150_AUDIT_APPS_SMMU_GR_BASE		0x15000000UL
#define SM8150_AUDIT_APPS_SMMU_GR_SIZE		0x2000U
#define SM8150_AUDIT_APPS_SMMU_CB_BASE		0x15080000UL
#define SM8150_AUDIT_APPS_SMMU_CB_SIZE		0x3c000U
#define SM8150_AUDIT_APPS_SMMU_MAX_SMR		128U
#define SM8150_AUDIT_APPS_SMMU_MAX_CB		60U
#define SM8150_AUDIT_SMMU_CB_STRIDE		0x1000U
#define SM8150_AUDIT_SMMU_SCR0_OFF		0x0000U
#define SM8150_AUDIT_SMMU_IDR0_OFF		0x0020U
#define SM8150_AUDIT_SMMU_IDR1_OFF		0x0024U
#define SM8150_AUDIT_SMMU_SGFSR_OFF		0x0048U
#define SM8150_AUDIT_SMMU_SGFSYNR0_OFF		0x0050U
#define SM8150_AUDIT_SMMU_SGFSYNR1_OFF		0x0054U
#define SM8150_AUDIT_SMMU_SMR_BASE		0x0800U
#define SM8150_AUDIT_SMMU_S2CR_BASE		0x0c00U
#define SM8150_AUDIT_SMMU_CB_SCTLR_OFF		0x0000U
#define SM8150_AUDIT_SMMU_CB_FSR_OFF		0x0058U
#define SM8150_AUDIT_SMMU_CB_FSYNR0_OFF		0x0068U

#define SM8150_AUDIT_ADRENO_CB_BASE		0x02ca8000UL
#define SM8150_AUDIT_ADRENO_CB_SIZE		0x5000U
#define SM8150_AUDIT_ADRENO_NUM_CB		5U
#define SM8150_AUDIT_ADRENO_SMMU_OWNER		"2ca0000.iommu"

#define SM8150_AUDIT_LLCC_TRP_BASE		0x09600000UL
#define SM8150_AUDIT_LLCC_TRP_SIZE		0x28000U
#define SM8150_AUDIT_LLCC_CMN_BASE		0x09630000UL
#define SM8150_AUDIT_LLCC_CMN_SIZE		0x8000U
#define SM8150_AUDIT_LLCC_NUM_SLICES		32U
#define SM8150_AUDIT_LLCC_TRP_STS_OFF(s)	(0x0004U + 0x1000U * (s))
#define SM8150_AUDIT_LLCC_TRP_ATTR0_OFF(s)	(0x21000U + 0x8U * (s))
#define SM8150_AUDIT_LLCC_TRP_ATTR1_OFF(s)	(0x21004U + 0x8U * (s))
#define SM8150_AUDIT_LLCC_DIS_CAP_OFF		0x21f00U
#define SM8150_AUDIT_LLCC_PCB_ACT_OFF		0x21f04U
#define SM8150_AUDIT_LLCC_HW_INFO_OFF		0x0000U
#define SM8150_AUDIT_LLCC_CMN_STS0_OFF		0x000cU

#define SM8150_AUDIT_EPSS_EN_OFF		0x0000U
#define SM8150_AUDIT_EPSS_DCVS_OFF		0x00bcU
#define SM8150_AUDIT_EPSS_VOTE_OFF		0x0704U
#define SM8150_AUDIT_EPSS_PERF_OFF		0x0920U

#define SM8150_AUDIT_NOC_COREID_OFF		0x0000U
#define SM8150_AUDIT_NOC_REVID_OFF		0x0004U
#define SM8150_AUDIT_NOC_MAINCTL_LO_OFF		0x0008U
#define SM8150_AUDIT_NOC_MAINCTL_HI_OFF		0x000cU
#define SM8150_AUDIT_NOC_LIMITBW_LO_OFF		0x0018U
#define SM8150_AUDIT_NOC_SHAPING_LO_OFF		0x0020U

/* Plane 4: PDC and GICv3 */
#define SM8150_AUDIT_PDC_APPS_BASE		0x0b220000UL
#define SM8150_AUDIT_PDC_APPS_SIZE		0x1100U
#define SM8150_AUDIT_PDC_IRQ_EN_BASE		0x0010U
#define SM8150_AUDIT_PDC_IRQ_EN_BANKS		4U
#define SM8150_AUDIT_PDC_IRQ_CFG_BASE		0x0110U
#define SM8150_AUDIT_PDC_NUM_PINS		126U
#define SM8150_AUDIT_PDC_VER_OFF		0x1000U
#define SM8150_AUDIT_PDC_PARAM_OFF		0x100cU

#define SM8150_AUDIT_GICD_BASE			0x17a00000UL
#define SM8150_AUDIT_GICD_SIZE			0x10000U
#define SM8150_AUDIT_GICD_CTLR_OFF		0x0000U
#define SM8150_AUDIT_GICD_TYPER_OFF		0x0004U
#define SM8150_AUDIT_GICD_ISENABLER_BASE	0x0100U
#define SM8150_AUDIT_GICD_ISPENDR_BASE		0x0200U
#define SM8150_AUDIT_GICD_ISACTIVER_BASE	0x0300U
#define SM8150_AUDIT_GICD_NUM_BANKS		32U

#define SM8150_AUDIT_GICR_BASE			0x17a60000UL
#define SM8150_AUDIT_GICR_SIZE			0x100000U
#define SM8150_AUDIT_GICR_NUM_CPUS		8U
#define SM8150_AUDIT_GICR_CPU_STRIDE		0x20000U
#define SM8150_AUDIT_GICR_WAKER_OFF		0x00014U
#define SM8150_AUDIT_GICR_ISENABLER0_OFF	0x10100U
#define SM8150_AUDIT_GICR_ISPENDR0_OFF		0x10200U
#define SM8150_AUDIT_GICR_ISACTIVER0_OFF	0x10300U

enum sm8150_audit_reg_type {
	SM8150_REG_CBCR = 0,
	SM8150_REG_CMD_RCGR,
	SM8150_REG_GDSCR,
	SM8150_REG_PLL_MODE,
};

enum sm8150_audit_gate_dom {
	SM8150_GATE_GCC = 0,
	SM8150_GATE_GPUCC,
	SM8150_GATE_VIDEOCC,
	SM8150_GATE_CAMCC,
	SM8150_GATE_DISPCC,
};

struct sm8150_audit_aperture {
	const char *name;
	phys_addr_t base;
	u32 size;
};

struct sm8150_audit_gate {
	u8 dom;
	u8 ap_idx;
	u32 offset;
	u32 pa;
	u32 mask;
	u32 expect;
};

struct sm8150_audit_cc_reg {
	const char *name;
	u32 pa;
	u32 offset;
	u8 ap_idx;
	u8 type;
};

struct sm8150_audit_noc_port {
	const char *noc;
	const char *qnode;
	const char *requires_bcm;
	const char *owner_dev_name;
	u32 pa;
	u16 page_off;
	u16 gate_start;
	u8 page_idx;
	u8 port_index;
	u8 gate_count;
	bool requires_dynamic_pm;
};

struct sm8150_audit_spmi_reg {
	const char *pmic;
	const char *vrm_name;
	const char *dt_alias;
	const char *cls;
	u16 base;
	u16 ppid;
	u8 sid;
	u8 tail_off;
	u8 has_pd_ctl;
};

struct sm8150_audit_spmi_clk {
	const char *pmic;
	const char *vrm_name;
	const char *clk_name;
	u16 base;
	u16 ppid;
	u8 sid;
};

static const struct sm8150_audit_aperture sm8150_audit_gcc_runs[] = {
	{ "gcc_safe_run_0", 0x00100000UL, 0xe000U },
	{ "gcc_safe_run_1", 0x0010f000UL, 0x10000U },
	{ "gcc_safe_run_2", 0x00122000UL, 0x1000U },
	{ "gcc_safe_run_3", 0x00124000UL, 0x1000U },
	{ "gcc_safe_run_4", 0x00132000UL, 0x9000U },
	{ "gcc_safe_run_5", 0x0013c000UL, 0xa000U },
	{ "gcc_safe_run_6", 0x00147000UL, 0x3000U },
	{ "gcc_safe_run_7", 0x0014b000UL, 0xd000U },
	{ "gcc_safe_run_8", 0x0015a000UL, 0x2000U },
	{ "gcc_safe_run_9", 0x00162000UL, 0xe000U },
	{ "gcc_safe_run_10", 0x00171000UL, 0x8000U },
	{ "gcc_safe_run_11", 0x0017a000UL, 0xb000U },
	{ "gcc_safe_run_12", 0x00186000UL, 0x9000U },
	{ "gcc_safe_run_13", 0x00190000UL, 0xd000U },
};

static const struct sm8150_audit_aperture sm8150_audit_gpucc_apertures[] = {
	{ "gpu_cc_low", 0x02c90000UL, 0x4000U },
	{ "gpu_cc_high", 0x02c95000UL, 0xa000U },
};

static const struct sm8150_audit_aperture sm8150_audit_epss_domains[] = {
	{ "epss_osm_l3", 0x18321000UL, 0x1400U },
	{ "epss_osm_silver_cluster0", 0x18323000UL, 0x1400U },
	{ "epss_osm_gold_cluster1", 0x18325800UL, 0x1400U },
	{ "epss_osm_prime_cluster2", 0x18327800UL, 0x1400U },
};

static const phys_addr_t sm8150_audit_noc_pages[] = {
	0x016eb000UL, 0x016ed000UL, 0x016e4000UL, 0x016e6000UL,
	0x016e8000UL, 0x01735000UL, 0x01739000UL, 0x01736000UL,
	0x01737000UL, 0x01728000UL, 0x01706000UL, 0x01708000UL,
	0x0172d000UL, 0x01731000UL, 0x01712000UL, 0x01714000UL,
	0x01716000UL, 0x01724000UL, 0x096ae000UL, 0x096b6000UL,
	0x096b7000UL, 0x096ad000UL, 0x096b4000UL, 0x096af000UL,
	0x096b5000UL, 0x096b2000UL, 0x096b1000UL, 0x096b0000UL,
	0x096b3000UL, 0x0174a000UL, 0x0174b000UL, 0x01749000UL,
	0x0174c000UL, 0x0174d000UL, 0x0174e000UL, 0x0174f000UL,
	0x01750000UL, 0x01751000UL, 0x0162c000UL, 0x01629000UL,
};

static const struct sm8150_audit_gate sm8150_audit_gpucc_gates[] = {
	{ SM8150_GATE_GCC, 10, 0x0004U, 0x00171004U, 0x80000000U,
	  0x00000000U },
};

static const struct sm8150_audit_gate sm8150_audit_videocc_gates[] = {
	{ SM8150_GATE_GCC, 0, 0xb004U, 0x0010b004U, 0x80000000U,
	  0x00000000U },
};

static const struct sm8150_audit_gate sm8150_audit_camcc_gates[] = {
	{ SM8150_GATE_GCC, 0, 0xb008U, 0x0010b008U, 0x80000000U,
	  0x00000000U },
};

static const struct sm8150_audit_gate sm8150_audit_dispcc_gates[] = {
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
};

static const struct sm8150_audit_gate sm8150_audit_adreno_smmu_gates[] = {
	{ SM8150_GATE_GCC, 10, 0x0004U, 0x00171004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GPUCC, 0, 0x106cU, 0x02c9106cU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GPUCC, 0, 0x1078U, 0x02c91078U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x000cU, 0x0017100cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0018U, 0x00171018U, 0x80000000U,
	  0x00000000U },
};

static const struct sm8150_audit_gate sm8150_audit_noc_gates[] = {
	{ SM8150_GATE_GCC, 0, 0x6004U, 0x00106004U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0x6014U, 0x00106014U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x6004U, 0x00177004U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 10, 0x60c0U, 0x001770c0U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 1, 0x0004U, 0x0010f004U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 1, 0x007cU, 0x0010f07cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 1, 0x1004U, 0x00110004U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 1, 0x107cU, 0x0011007cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 9, 0x9004U, 0x0016b004U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 9, 0x901cU, 0x0016b01cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 12, 0x7004U, 0x0018d004U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 12, 0x701cU, 0x0018d01cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0004U, 0x00171004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GPUCC, 0, 0x106cU, 0x02c9106cU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GPUCC, 0, 0x1078U, 0x02c91078U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x000cU, 0x0017100cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0018U, 0x00171018U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0004U, 0x00171004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GPUCC, 0, 0x106cU, 0x02c9106cU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GPUCC, 0, 0x1078U, 0x02c91078U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x000cU, 0x0017100cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0018U, 0x00171018U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0004U, 0x00171004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GPUCC, 0, 0x106cU, 0x02c9106cU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GPUCC, 0, 0x1078U, 0x02c91078U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x000cU, 0x0017100cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 10, 0x0018U, 0x00171018U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_DISPCC, 0, 0x3000U, 0x0af03000U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb020U, 0x0010b020U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_DISPCC, 0, 0x3000U, 0x0af03000U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb020U, 0x0010b020U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_DISPCC, 0, 0x3000U, 0x0af03000U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb020U, 0x0010b020U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb008U, 0x0010b008U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_CAMCC, 0, 0xc1bcU, 0x0ad0c1bcU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb01cU, 0x0010b01cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb008U, 0x0010b008U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_CAMCC, 0, 0xc1bcU, 0x0ad0c1bcU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb01cU, 0x0010b01cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb008U, 0x0010b008U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_CAMCC, 0, 0xc1bcU, 0x0ad0c1bcU, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb018U, 0x0010b018U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_DISPCC, 0, 0x3000U, 0x0af03000U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb020U, 0x0010b020U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_DISPCC, 0, 0x3000U, 0x0af03000U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb020U, 0x0010b020U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb00cU, 0x0010b00cU, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_DISPCC, 0, 0x3000U, 0x0af03000U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb020U, 0x0010b020U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb004U, 0x0010b004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_VIDEOCC, 0, 0x0814U, 0x0ab00814U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb014U, 0x0010b014U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb004U, 0x0010b004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_VIDEOCC, 0, 0x0814U, 0x0ab00814U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb014U, 0x0010b014U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_GCC, 0, 0xb004U, 0x0010b004U, 0x80000000U,
	  0x00000000U },
	{ SM8150_GATE_VIDEOCC, 0, 0x0814U, 0x0ab00814U, 0x80000000U,
	  0x80000000U },
	{ SM8150_GATE_GCC, 0, 0xb010U, 0x0010b010U, 0x80000000U,
	  0x00000000U },
};

static const struct sm8150_audit_cc_reg sm8150_audit_gcc_regs[] = {
	{ "gpll0_out_even", 0x00100000U, 0x0000U, 0, SM8150_REG_PLL_MODE },
	{ "emac_gdsc", 0x00106004U, 0x6004U, 0, SM8150_REG_GDSCR },
	{ "gcc_emac_axi_clk", 0x00106010U, 0x6010U, 0, SM8150_REG_CBCR },
	{ "gcc_emac_slv_ahb_clk", 0x00106014U, 0x6014U, 0, SM8150_REG_CBCR },
	{ "gcc_emac_rgmii_clk", 0x00106018U, 0x6018U, 0, SM8150_REG_CBCR },
	{ "gcc_emac_rgmii_clk_src", 0x0010601cU, 0x601cU, 0, SM8150_REG_CMD_RCGR },
	{ "gcc_emac_ptp_clk", 0x00106034U, 0x6034U, 0, SM8150_REG_CBCR },
	{ "gcc_emac_ptp_clk_src", 0x00106038U, 0x6038U, 0, SM8150_REG_CMD_RCGR },
	{ "gcc_video_ahb_clk", 0x0010b004U, 0xb004U, 0, SM8150_REG_CBCR },
	{ "gcc_camera_ahb_clk", 0x0010b008U, 0xb008U, 0, SM8150_REG_CBCR },
	{ "gcc_disp_ahb_clk", 0x0010b00cU, 0xb00cU, 0, SM8150_REG_CBCR },
	{ "gcc_qmip_video_cvp_ahb_clk", 0x0010b010U, 0xb010U, 0, SM8150_REG_CBCR },
	{ "gcc_qmip_video_vcodec_ahb_clk", 0x0010b014U, 0xb014U, 0, SM8150_REG_CBCR },
	{ "gcc_qmip_camera_nrt_ahb_clk", 0x0010b018U, 0xb018U, 0, SM8150_REG_CBCR },
	{ "gcc_qmip_camera_rt_ahb_clk", 0x0010b01cU, 0xb01cU, 0, SM8150_REG_CBCR },
	{ "gcc_qmip_disp_ahb_clk", 0x0010b020U, 0xb020U, 0, SM8150_REG_CBCR },
	{ "gcc_video_axi0_clk", 0x0010b024U, 0xb024U, 0, SM8150_REG_CBCR },
	{ "gcc_video_axi1_clk", 0x0010b028U, 0xb028U, 0, SM8150_REG_CBCR },
	{ "gcc_video_axic_clk", 0x0010b02cU, 0xb02cU, 0, SM8150_REG_CBCR },
	{ "gcc_camera_hf_axi_clk", 0x0010b030U, 0xb030U, 0, SM8150_REG_CBCR },
	{ "gcc_camera_sf_axi_clk", 0x0010b034U, 0xb034U, 0, SM8150_REG_CBCR },
	{ "gcc_disp_hf_axi_clk", 0x0010b038U, 0xb038U, 0, SM8150_REG_CBCR },
	{ "gcc_disp_sf_axi_clk", 0x0010b03cU, 0xb03cU, 0, SM8150_REG_CBCR },
	{ "gcc_video_xo_clk", 0x0010b040U, 0xb040U, 0, SM8150_REG_CBCR },
	{ "gcc_camera_xo_clk", 0x0010b044U, 0xb044U, 0, SM8150_REG_CBCR },
	{ "gcc_disp_xo_clk", 0x0010b048U, 0xb048U, 0, SM8150_REG_CBCR },
	{ "usb30_prim_gdsc", 0x0010f004U, 0x0004U, 1, SM8150_REG_GDSCR },
	{ "gcc_usb30_prim_master_clk", 0x0010f010U, 0x0010U, 1, SM8150_REG_CBCR },
	{ "gcc_usb30_prim_sleep_clk", 0x0010f014U, 0x0014U, 1, SM8150_REG_CBCR },
	{ "gcc_usb30_prim_mock_utmi_clk", 0x0010f018U, 0x0018U, 1, SM8150_REG_CBCR },
	{ "gcc_usb30_prim_master_clk_src", 0x0010f01cU, 0x001cU, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_usb30_prim_mock_utmi_clk_src", 0x0010f034U, 0x0034U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_usb3_prim_phy_aux_clk", 0x0010f050U, 0x0050U, 1, SM8150_REG_CBCR },
	{ "gcc_usb3_prim_phy_com_aux_clk", 0x0010f054U, 0x0054U, 1, SM8150_REG_CBCR },
	{ "gcc_usb3_prim_phy_aux_clk_src", 0x0010f060U, 0x0060U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_cfg_noc_usb3_prim_axi_clk", 0x0010f078U, 0x0078U, 1, SM8150_REG_CBCR },
	{ "gcc_aggre_usb3_prim_axi_clk", 0x0010f07cU, 0x007cU, 1, SM8150_REG_CBCR },
	{ "usb30_sec_gdsc", 0x00110004U, 0x1004U, 1, SM8150_REG_GDSCR },
	{ "gcc_usb30_sec_master_clk", 0x00110010U, 0x1010U, 1, SM8150_REG_CBCR },
	{ "gcc_usb30_sec_sleep_clk", 0x00110014U, 0x1014U, 1, SM8150_REG_CBCR },
	{ "gcc_usb30_sec_mock_utmi_clk", 0x00110018U, 0x1018U, 1, SM8150_REG_CBCR },
	{ "gcc_usb30_sec_master_clk_src", 0x0011001cU, 0x101cU, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_usb30_sec_mock_utmi_clk_src", 0x00110034U, 0x1034U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_usb3_sec_phy_aux_clk", 0x00110050U, 0x1050U, 1, SM8150_REG_CBCR },
	{ "gcc_usb3_sec_phy_com_aux_clk", 0x00110054U, 0x1054U, 1, SM8150_REG_CBCR },
	{ "gcc_usb3_sec_phy_aux_clk_src", 0x00110060U, 0x1060U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_cfg_noc_usb3_sec_axi_clk", 0x00110078U, 0x1078U, 1, SM8150_REG_CBCR },
	{ "gcc_aggre_usb3_sec_axi_clk", 0x0011007cU, 0x107cU, 1, SM8150_REG_CBCR },
	{ "gcc_sdcc2_apps_clk", 0x00114004U, 0x5004U, 1, SM8150_REG_CBCR },
	{ "gcc_sdcc2_ahb_clk", 0x00114008U, 0x5008U, 1, SM8150_REG_CBCR },
	{ "gcc_sdcc2_apps_clk_src", 0x0011400cU, 0x500cU, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_sdcc4_apps_clk", 0x00116004U, 0x7004U, 1, SM8150_REG_CBCR },
	{ "gcc_sdcc4_ahb_clk", 0x00116008U, 0x7008U, 1, SM8150_REG_CBCR },
	{ "gcc_sdcc4_apps_clk_src", 0x0011600cU, 0x700cU, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap_0_m_ahb_clk", 0x00117004U, 0x8004U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap_0_s_ahb_clk", 0x00117008U, 0x8008U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s0_clk", 0x00117144U, 0x8144U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s0_clk_src", 0x00117148U, 0x8148U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s1_clk", 0x00117274U, 0x8274U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s1_clk_src", 0x00117278U, 0x8278U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s2_clk", 0x001173a4U, 0x83a4U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s2_clk_src", 0x001173a8U, 0x83a8U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s3_clk", 0x001174d4U, 0x84d4U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s3_clk_src", 0x001174d8U, 0x84d8U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s4_clk", 0x00117604U, 0x8604U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s4_clk_src", 0x00117608U, 0x8608U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s5_clk", 0x00117734U, 0x8734U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s5_clk_src", 0x00117738U, 0x8738U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s6_clk", 0x00117864U, 0x8864U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s6_clk_src", 0x00117868U, 0x8868U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap0_s7_clk", 0x00117994U, 0x8994U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap0_s7_clk_src", 0x00117998U, 0x8998U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap_1_m_ahb_clk", 0x00118004U, 0x9004U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap_1_s_ahb_clk", 0x00118008U, 0x9008U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s0_clk", 0x00118144U, 0x9144U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s0_clk_src", 0x00118148U, 0x9148U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap1_s1_clk", 0x00118274U, 0x9274U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s1_clk_src", 0x00118278U, 0x9278U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap1_s2_clk", 0x001183a4U, 0x93a4U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s2_clk_src", 0x001183a8U, 0x93a8U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap1_s3_clk", 0x001184d4U, 0x94d4U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s3_clk_src", 0x001184d8U, 0x94d8U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap1_s4_clk", 0x00118604U, 0x9604U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s4_clk_src", 0x00118608U, 0x9608U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap1_s5_clk", 0x00118734U, 0x9734U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap1_s5_clk_src", 0x00118738U, 0x9738U, 1, SM8150_REG_CMD_RCGR },
	{ "gpll7", 0x0011a000U, 0xb000U, 1, SM8150_REG_PLL_MODE },
	{ "gpll9", 0x0011c000U, 0xd000U, 1, SM8150_REG_PLL_MODE },
	{ "gcc_qupv3_wrap_2_m_ahb_clk", 0x0011e004U, 0xf004U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap_2_s_ahb_clk", 0x0011e008U, 0xf008U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s0_clk", 0x0011e144U, 0xf144U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s0_clk_src", 0x0011e148U, 0xf148U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap2_s1_clk", 0x0011e274U, 0xf274U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s1_clk_src", 0x0011e278U, 0xf278U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap2_s2_clk", 0x0011e3a4U, 0xf3a4U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s2_clk_src", 0x0011e3a8U, 0xf3a8U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap2_s3_clk", 0x0011e4d4U, 0xf4d4U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s3_clk_src", 0x0011e4d8U, 0xf4d8U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap2_s4_clk", 0x0011e604U, 0xf604U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s4_clk_src", 0x0011e608U, 0xf608U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_qupv3_wrap2_s5_clk", 0x0011e734U, 0xf734U, 1, SM8150_REG_CBCR },
	{ "gcc_qupv3_wrap2_s5_clk_src", 0x0011e738U, 0xf738U, 1, SM8150_REG_CMD_RCGR },
	{ "gcc_pdm_ahb_clk", 0x00133004U, 0x1004U, 4, SM8150_REG_CBCR },
	{ "gcc_pdm_xo4_clk", 0x00133008U, 0x1008U, 4, SM8150_REG_CBCR },
	{ "gcc_pdm2_clk", 0x0013300cU, 0x100cU, 4, SM8150_REG_CBCR },
	{ "gcc_pdm2_clk_src", 0x00133010U, 0x1010U, 4, SM8150_REG_CMD_RCGR },
	{ "gcc_prng_ahb_clk", 0x00134004U, 0x2004U, 4, SM8150_REG_CBCR },
	{ "gcc_tsif_ahb_clk", 0x00136004U, 0x4004U, 4, SM8150_REG_CBCR },
	{ "gcc_tsif_ref_clk", 0x00136008U, 0x4008U, 4, SM8150_REG_CBCR },
	{ "gcc_tsif_inactivity_timers_clk", 0x0013600cU, 0x400cU, 4, SM8150_REG_CBCR },
	{ "gcc_tsif_ref_clk_src", 0x00136010U, 0x4010U, 4, SM8150_REG_CMD_RCGR },
	{ "gcc_boot_rom_ahb_clk", 0x00138004U, 0x6004U, 4, SM8150_REG_CBCR },
	{ "gcc_cpuss_gnoc_clk", 0x00148004U, 0x1004U, 6, SM8150_REG_CBCR },
	{ "gcc_cpuss_rbcpr_clk", 0x00148008U, 0x1008U, 6, SM8150_REG_CBCR },
	{ "gcc_cpuss_dvm_bus_clk", 0x00148190U, 0x1190U, 6, SM8150_REG_CBCR },
	{ "gcc_qspi_cnoc_periph_ahb_clk", 0x0014b000U, 0x0000U, 7, SM8150_REG_CBCR },
	{ "gcc_qspi_core_clk", 0x0014b004U, 0x0004U, 7, SM8150_REG_CBCR },
	{ "gcc_qspi_core_clk_src", 0x0014b008U, 0x0008U, 7, SM8150_REG_CMD_RCGR },
	{ "gcc_npu_cfg_ahb_clk", 0x0014d004U, 0x2004U, 7, SM8150_REG_CBCR },
	{ "gcc_npu_axi_clk", 0x0014d008U, 0x2008U, 7, SM8150_REG_CBCR },
	{ "gcc_npu_trig_clk", 0x0014d00cU, 0x200cU, 7, SM8150_REG_CBCR },
	{ "gcc_npu_at_clk", 0x0014d010U, 0x2010U, 7, SM8150_REG_CBCR },
	{ "gcc_gp1_clk", 0x00164000U, 0x2000U, 9, SM8150_REG_CBCR },
	{ "gcc_gp1_clk_src", 0x00164004U, 0x2004U, 9, SM8150_REG_CMD_RCGR },
	{ "gcc_gp2_clk", 0x00165000U, 0x3000U, 9, SM8150_REG_CBCR },
	{ "gcc_gp2_clk_src", 0x00165004U, 0x3004U, 9, SM8150_REG_CMD_RCGR },
	{ "gcc_gp3_clk", 0x00166000U, 0x4000U, 9, SM8150_REG_CBCR },
	{ "gcc_gp3_clk_src", 0x00166004U, 0x4004U, 9, SM8150_REG_CMD_RCGR },
	{ "pcie_0_gdsc", 0x0016b004U, 0x9004U, 9, SM8150_REG_GDSCR },
	{ "gcc_pcie_0_slv_q2a_axi_clk", 0x0016b010U, 0x9010U, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_0_slv_axi_clk", 0x0016b014U, 0x9014U, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_0_mstr_axi_clk", 0x0016b018U, 0x9018U, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_0_cfg_ahb_clk", 0x0016b01cU, 0x901cU, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_0_aux_clk", 0x0016b020U, 0x9020U, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_0_pipe_clk", 0x0016b024U, 0x9024U, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_0_aux_clk_src", 0x0016b02cU, 0x902cU, 9, SM8150_REG_CMD_RCGR },
	{ "gcc_pcie_phy_aux_clk", 0x0016f004U, 0xd004U, 9, SM8150_REG_CBCR },
	{ "gcc_pcie_phy_refgen_clk_src", 0x0016f014U, 0xd014U, 9, SM8150_REG_CMD_RCGR },
	{ "gcc_pcie0_phy_refgen_clk", 0x0016f02cU, 0xd02cU, 9, SM8150_REG_CBCR },
	{ "gcc_pcie1_phy_refgen_clk", 0x0016f030U, 0xd030U, 9, SM8150_REG_CBCR },
	{ "gcc_gpu_cfg_ahb_clk", 0x00171004U, 0x0004U, 10, SM8150_REG_CBCR },
	{ "gcc_gpu_memnoc_gfx_clk", 0x0017100cU, 0x000cU, 10, SM8150_REG_CBCR },
	{ "gcc_gpu_snoc_dvm_gfx_clk", 0x00171018U, 0x0018U, 10, SM8150_REG_CBCR },
	{ "gcc_ddrss_gpu_axi_clk", 0x00171154U, 0x0154U, 10, SM8150_REG_CBCR },
	{ "ufs_card_gdsc", 0x00175004U, 0x4004U, 10, SM8150_REG_GDSCR },
	{ "gcc_ufs_card_axi_hw_ctl_clk", 0x00175010U, 0x4010U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_card_ahb_clk", 0x00175014U, 0x4014U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_card_axi_clk_src", 0x00175020U, 0x4020U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_ufs_card_unipro_core_hw_ctl_clk", 0x00175058U, 0x4058U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_card_ice_core_hw_ctl_clk", 0x0017505cU, 0x405cU, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_card_ice_core_clk_src", 0x00175060U, 0x4060U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_ufs_card_unipro_core_clk_src", 0x00175078U, 0x4078U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_ufs_card_phy_aux_hw_ctl_clk", 0x00175090U, 0x4090U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_card_phy_aux_clk_src", 0x00175094U, 0x4094U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_aggre_ufs_card_axi_hw_ctl_clk", 0x001750c0U, 0x40c0U, 10, SM8150_REG_CBCR },
	{ "ufs_phy_gdsc", 0x00177004U, 0x6004U, 10, SM8150_REG_GDSCR },
	{ "gcc_ufs_phy_axi_hw_ctl_clk", 0x00177010U, 0x6010U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_phy_ahb_clk", 0x00177014U, 0x6014U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_phy_axi_clk_src", 0x00177020U, 0x6020U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_ufs_phy_unipro_core_hw_ctl_clk", 0x00177058U, 0x6058U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_phy_ice_core_hw_ctl_clk", 0x0017705cU, 0x605cU, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_phy_ice_core_clk_src", 0x00177060U, 0x6060U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_ufs_phy_unipro_core_clk_src", 0x00177078U, 0x6078U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_ufs_phy_phy_aux_hw_ctl_clk", 0x00177090U, 0x6090U, 10, SM8150_REG_CBCR },
	{ "gcc_ufs_phy_phy_aux_clk_src", 0x00177094U, 0x6094U, 10, SM8150_REG_CMD_RCGR },
	{ "gcc_aggre_ufs_phy_axi_hw_ctl_clk", 0x001770c0U, 0x60c0U, 10, SM8150_REG_CBCR },
	{ "hlos1_vote_aggre_noc_mmu_audio_tbu_gdsc",
	  0x0017d040U, 0x3040U, 11, SM8150_REG_GDSCR },
	{ "hlos1_vote_aggre_noc_mmu_tbu1_gdsc", 0x0017d044U, 0x3044U, 11, SM8150_REG_GDSCR },
	{ "hlos1_vote_aggre_noc_mmu_tbu2_gdsc", 0x0017d048U, 0x3048U, 11, SM8150_REG_GDSCR },
	{ "hlos1_vote_aggre_noc_mmu_pcie_tbu_gdsc",
	  0x0017d04cU, 0x304cU, 11, SM8150_REG_GDSCR },
	{ "hlos1_vote_mmnoc_mmu_tbu_hf0_gdsc", 0x0017d050U, 0x3050U, 11, SM8150_REG_GDSCR },
	{ "hlos1_vote_mmnoc_mmu_tbu_sf_gdsc", 0x0017d054U, 0x3054U, 11, SM8150_REG_GDSCR },
	{ "hlos1_vote_mmnoc_mmu_tbu_hf1_gdsc", 0x0017d058U, 0x3058U, 11, SM8150_REG_GDSCR },
	{ "gcc_ufs_mem_clkref_clk", 0x0018c000U, 0x6000U, 12, SM8150_REG_CBCR },
	{ "gcc_ufs_card_clkref_clk", 0x0018c004U, 0x6004U, 12, SM8150_REG_CBCR },
	{ "gcc_usb3_prim_clkref_clk", 0x0018c008U, 0x6008U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_0_clkref_clk", 0x0018c00cU, 0x600cU, 12, SM8150_REG_CBCR },
	{ "gcc_gpu_iref_clk", 0x0018c010U, 0x6010U, 12, SM8150_REG_CBCR },
	{ "gcc_usb3_sec_clkref_clk", 0x0018c028U, 0x6028U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_clkref_clk", 0x0018c02cU, 0x602cU, 12, SM8150_REG_CBCR },
	{ "pcie_1_gdsc", 0x0018d004U, 0x7004U, 12, SM8150_REG_GDSCR },
	{ "gcc_pcie_1_slv_q2a_axi_clk", 0x0018d010U, 0x7010U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_slv_axi_clk", 0x0018d014U, 0x7014U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_mstr_axi_clk", 0x0018d018U, 0x7018U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_cfg_ahb_clk", 0x0018d01cU, 0x701cU, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_aux_clk", 0x0018d020U, 0x7020U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_pipe_clk", 0x0018d024U, 0x7024U, 12, SM8150_REG_CBCR },
	{ "gcc_pcie_1_aux_clk_src", 0x0018d02cU, 0x702cU, 12, SM8150_REG_CMD_RCGR },
	{ "gcc_aggre_noc_pcie_tbu_clk", 0x00190018U, 0x0018U, 13, SM8150_REG_CBCR },
};

static const struct sm8150_audit_cc_reg sm8150_audit_gpucc_regs[] = {
	{ "gpu_cc_pll1", 0x02c90100U, 0x0100U, 0, SM8150_REG_PLL_MODE },
	{ "gpu_cc_cxo_aon_clk", 0x02c91004U, 0x1004U, 0, SM8150_REG_CBCR },
	{ "gpu_gx_gdsc", 0x02c9100cU, 0x100cU, 0, SM8150_REG_GDSCR },
	{ "gpu_cc_gx_gmu_clk", 0x02c91064U, 0x1064U, 0, SM8150_REG_CBCR },
	{ "gpu_cc_ahb_clk", 0x02c91078U, 0x1078U, 0, SM8150_REG_CBCR },
	{ "gpu_cc_crc_ahb_clk", 0x02c9107cU, 0x107cU, 0, SM8150_REG_CBCR },
	{ "gpu_cc_cx_apb_clk", 0x02c91088U, 0x1088U, 0, SM8150_REG_CBCR },
	{ "gpu_cc_cx_snoc_dvm_clk", 0x02c9108cU, 0x108cU, 0, SM8150_REG_CBCR },
	{ "gpu_cc_cx_gmu_clk", 0x02c91098U, 0x1098U, 0, SM8150_REG_CBCR },
	{ "gpu_cc_cxo_clk", 0x02c9109cU, 0x109cU, 0, SM8150_REG_CBCR },
	{ "gpu_cc_gmu_clk_src", 0x02c91120U, 0x1120U, 0, SM8150_REG_CMD_RCGR },
};

static const struct sm8150_audit_cc_reg sm8150_audit_videocc_regs[] = {
	{ "video_pll0", 0x0ab0042cU, 0x042cU, 0, SM8150_REG_PLL_MODE },
	{ "video_cc_iris_clk_src", 0x0ab007f0U, 0x07f0U, 0, SM8150_REG_CMD_RCGR },
	{ "venus_gdsc", 0x0ab00814U, 0x0814U, 0, SM8150_REG_GDSCR },
	{ "video_cc_mvsc_core_clk", 0x0ab00850U, 0x0850U, 0, SM8150_REG_CBCR },
	{ "vcodec0_gdsc", 0x0ab00874U, 0x0874U, 0, SM8150_REG_GDSCR },
	{ "video_cc_mvs0_core_clk", 0x0ab00890U, 0x0890U, 0, SM8150_REG_CBCR },
	{ "vcodec1_gdsc", 0x0ab008b4U, 0x08b4U, 0, SM8150_REG_GDSCR },
	{ "video_cc_mvs1_core_clk", 0x0ab008d0U, 0x08d0U, 0, SM8150_REG_CBCR },
	{ "video_cc_iris_ahb_clk", 0x0ab008f4U, 0x08f4U, 0, SM8150_REG_CBCR },
};

static const struct sm8150_audit_cc_reg sm8150_audit_camcc_regs[] = {
	{ "cam_cc_pll0_out_odd", 0x0ad00000U, 0x0000U, 0, SM8150_REG_PLL_MODE },
	{ "cam_cc_pll1_out_even", 0x0ad01000U, 0x1000U, 0, SM8150_REG_PLL_MODE },
	{ "cam_cc_pll2_out_main", 0x0ad02000U, 0x2000U, 0, SM8150_REG_PLL_MODE },
	{ "cam_cc_pll3_out_even", 0x0ad03000U, 0x3000U, 0, SM8150_REG_PLL_MODE },
	{ "cam_cc_pll4_out_even", 0x0ad04000U, 0x4000U, 0, SM8150_REG_PLL_MODE },
	{ "cam_cc_mclk0_clk_src", 0x0ad05004U, 0x5004U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_mclk0_clk", 0x0ad0501cU, 0x501cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_mclk1_clk_src", 0x0ad05024U, 0x5024U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_mclk1_clk", 0x0ad0503cU, 0x503cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_mclk2_clk_src", 0x0ad05044U, 0x5044U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_mclk2_clk", 0x0ad0505cU, 0x505cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_mclk3_clk_src", 0x0ad05064U, 0x5064U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_mclk3_clk", 0x0ad0507cU, 0x507cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_csi0phytimer_clk_src", 0x0ad06004U, 0x6004U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_csi0phytimer_clk", 0x0ad0601cU, 0x601cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_csiphy0_clk", 0x0ad06020U, 0x6020U, 0, SM8150_REG_CBCR },
	{ "cam_cc_csi1phytimer_clk_src", 0x0ad06028U, 0x6028U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_csi1phytimer_clk", 0x0ad06040U, 0x6040U, 0, SM8150_REG_CBCR },
	{ "cam_cc_csiphy1_clk", 0x0ad06044U, 0x6044U, 0, SM8150_REG_CBCR },
	{ "cam_cc_csi2phytimer_clk_src", 0x0ad0604cU, 0x604cU, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_csi2phytimer_clk", 0x0ad06064U, 0x6064U, 0, SM8150_REG_CBCR },
	{ "cam_cc_csiphy2_clk", 0x0ad06068U, 0x6068U, 0, SM8150_REG_CBCR },
	{ "cam_cc_csi3phytimer_clk_src", 0x0ad06070U, 0x6070U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_csi3phytimer_clk", 0x0ad06088U, 0x6088U, 0, SM8150_REG_CBCR },
	{ "cam_cc_csiphy3_clk", 0x0ad0608cU, 0x608cU, 0, SM8150_REG_CBCR },
	{ "bps_gdsc", 0x0ad07004U, 0x7004U, 0, SM8150_REG_GDSCR },
	{ "cam_cc_bps_clk_src", 0x0ad07010U, 0x7010U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_bps_clk", 0x0ad07028U, 0x7028U, 0, SM8150_REG_CBCR },
	{ "cam_cc_bps_axi_clk", 0x0ad07038U, 0x7038U, 0, SM8150_REG_CBCR },
	{ "cam_cc_fast_ahb_clk_src", 0x0ad0703cU, 0x703cU, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_bps_areg_clk", 0x0ad07054U, 0x7054U, 0, SM8150_REG_CBCR },
	{ "cam_cc_slow_ahb_clk_src", 0x0ad07058U, 0x7058U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_bps_ahb_clk", 0x0ad07070U, 0x7070U, 0, SM8150_REG_CBCR },
	{ "ipe_0_gdsc", 0x0ad08004U, 0x8004U, 0, SM8150_REG_GDSCR },
	{ "cam_cc_ipe_0_clk_src", 0x0ad08010U, 0x8010U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ipe_0_clk", 0x0ad08028U, 0x8028U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ipe_0_axi_clk", 0x0ad08038U, 0x8038U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ipe_0_areg_clk", 0x0ad0803cU, 0x803cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_ipe_0_ahb_clk", 0x0ad08040U, 0x8040U, 0, SM8150_REG_CBCR },
	{ "ipe_1_gdsc", 0x0ad09004U, 0x9004U, 0, SM8150_REG_GDSCR },
	{ "cam_cc_ipe_1_clk", 0x0ad09010U, 0x9010U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ipe_1_axi_clk", 0x0ad09020U, 0x9020U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ipe_1_areg_clk", 0x0ad09024U, 0x9024U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ipe_1_ahb_clk", 0x0ad09028U, 0x9028U, 0, SM8150_REG_CBCR },
	{ "ife_0_gdsc", 0x0ad0a004U, 0xa004U, 0, SM8150_REG_GDSCR },
	{ "cam_cc_ife_0_clk_src", 0x0ad0a010U, 0xa010U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_0_clk", 0x0ad0a028U, 0xa028U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_0_dsp_clk", 0x0ad0a038U, 0xa038U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_0_csid_clk_src", 0x0ad0a03cU, 0xa03cU, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_0_csid_clk", 0x0ad0a054U, 0xa054U, 0, SM8150_REG_CBCR },
	{ "cam_cc_cphy_rx_clk_src", 0x0ad0a064U, 0xa064U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_0_cphy_rx_clk", 0x0ad0a07cU, 0xa07cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_0_axi_clk", 0x0ad0a080U, 0xa080U, 0, SM8150_REG_CBCR },
	{ "ife_1_gdsc", 0x0ad0b004U, 0xb004U, 0, SM8150_REG_GDSCR },
	{ "cam_cc_ife_1_clk_src", 0x0ad0b010U, 0xb010U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_1_clk", 0x0ad0b028U, 0xb028U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_1_dsp_clk", 0x0ad0b030U, 0xb030U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_1_csid_clk_src", 0x0ad0b034U, 0xb034U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_1_csid_clk", 0x0ad0b04cU, 0xb04cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_1_cphy_rx_clk", 0x0ad0b054U, 0xb054U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_1_axi_clk", 0x0ad0b058U, 0xb058U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_lite_0_clk_src", 0x0ad0c004U, 0xc004U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_lite_0_clk", 0x0ad0c01cU, 0xc01cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_lite_0_csid_clk_src", 0x0ad0c020U, 0xc020U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_lite_0_csid_clk", 0x0ad0c038U, 0xc038U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_lite_0_cphy_rx_clk", 0x0ad0c040U, 0xc040U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_lite_1_clk_src", 0x0ad0c048U, 0xc048U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_lite_1_clk", 0x0ad0c060U, 0xc060U, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_lite_1_csid_clk_src", 0x0ad0c064U, 0xc064U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_ife_lite_1_csid_clk", 0x0ad0c07cU, 0xc07cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_ife_lite_1_cphy_rx_clk", 0x0ad0c084U, 0xc084U, 0, SM8150_REG_CBCR },
	{ "cam_cc_jpeg_clk_src", 0x0ad0c08cU, 0xc08cU, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_jpeg_clk", 0x0ad0c0a4U, 0xc0a4U, 0, SM8150_REG_CBCR },
	{ "cam_cc_icp_clk_src", 0x0ad0c0b8U, 0xc0b8U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_icp_clk", 0x0ad0c0d0U, 0xc0d0U, 0, SM8150_REG_CBCR },
	{ "cam_cc_icp_ahb_clk", 0x0ad0c0d8U, 0xc0d8U, 0, SM8150_REG_CBCR },
	{ "cam_cc_fd_core_clk_src", 0x0ad0c0e0U, 0xc0e0U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_fd_core_clk", 0x0ad0c0f8U, 0xc0f8U, 0, SM8150_REG_CBCR },
	{ "cam_cc_fd_core_uar_clk", 0x0ad0c100U, 0xc100U, 0, SM8150_REG_CBCR },
	{ "cam_cc_cci_0_clk_src", 0x0ad0c108U, 0xc108U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_cci_0_clk", 0x0ad0c120U, 0xc120U, 0, SM8150_REG_CBCR },
	{ "cam_cc_cci_1_clk_src", 0x0ad0c124U, 0xc124U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_cci_1_clk", 0x0ad0c13cU, 0xc13cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_lrme_clk_src", 0x0ad0c144U, 0xc144U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_lrme_clk", 0x0ad0c15cU, 0xc15cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_cpas_ahb_clk", 0x0ad0c168U, 0xc168U, 0, SM8150_REG_CBCR },
	{ "cam_cc_camnoc_axi_clk_src", 0x0ad0c170U, 0xc170U, 0, SM8150_REG_CMD_RCGR },
	{ "cam_cc_camnoc_axi_clk", 0x0ad0c18cU, 0xc18cU, 0, SM8150_REG_CBCR },
	{ "cam_cc_camnoc_dcd_xo_clk", 0x0ad0c194U, 0xc194U, 0, SM8150_REG_CBCR },
	{ "titan_top_gdsc", 0x0ad0c1bcU, 0xc1bcU, 0, SM8150_REG_GDSCR },
	{ "cam_cc_core_ahb_clk", 0x0ad0c1c8U, 0xc1c8U, 0, SM8150_REG_CBCR },
};

static const struct sm8150_audit_cc_reg sm8150_audit_dispcc_regs[] = {
	{ "disp_cc_pll0", 0x0af00000U, 0x0000U, 0, SM8150_REG_PLL_MODE },
	{ "disp_cc_pll1", 0x0af01000U, 0x1000U, 0, SM8150_REG_PLL_MODE },
	{ "disp_cc_mdss_pclk0_clk", 0x0af02004U, 0x2004U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_pclk1_clk", 0x0af02008U, 0x2008U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_mdp_clk", 0x0af0200cU, 0x200cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_rot_clk", 0x0af02014U, 0x2014U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_mdp_lut_clk", 0x0af0201cU, 0x201cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_vsync_clk", 0x0af02024U, 0x2024U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_byte0_clk", 0x0af02028U, 0x2028U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_byte0_intf_clk", 0x0af0202cU, 0x202cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_byte1_clk", 0x0af02030U, 0x2030U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_byte1_intf_clk", 0x0af02034U, 0x2034U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_esc0_clk", 0x0af02038U, 0x2038U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_esc1_clk", 0x0af0203cU, 0x203cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_link_clk", 0x0af02040U, 0x2040U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_link_intf_clk", 0x0af02044U, 0x2044U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_crypto_clk", 0x0af02048U, 0x2048U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_pixel_clk", 0x0af0204cU, 0x204cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_pixel1_clk", 0x0af02050U, 0x2050U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_aux_clk", 0x0af02054U, 0x2054U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_pixel2_clk", 0x0af02058U, 0x2058U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_link1_clk", 0x0af0205cU, 0x205cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_link1_intf_clk", 0x0af02060U, 0x2060U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_crypto1_clk", 0x0af02064U, 0x2064U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_dp_aux1_clk", 0x0af02068U, 0x2068U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_edp_pixel_clk", 0x0af0206cU, 0x206cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_edp_link_clk", 0x0af02070U, 0x2070U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_edp_link_intf_clk", 0x0af02074U, 0x2074U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_edp_aux_clk", 0x0af02078U, 0x2078U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_edp_gtc_clk", 0x0af0207cU, 0x207cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_ahb_clk", 0x0af02080U, 0x2080U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_pclk0_clk_src", 0x0af02098U, 0x2098U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_pclk1_clk_src", 0x0af020b0U, 0x20b0U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_mdp_clk_src", 0x0af020c8U, 0x20c8U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_rot_clk_src", 0x0af020e0U, 0x20e0U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_vsync_clk_src", 0x0af020f8U, 0x20f8U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_byte0_clk_src", 0x0af02110U, 0x2110U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_byte1_clk_src", 0x0af0212cU, 0x212cU, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_esc0_clk_src", 0x0af02148U, 0x2148U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_esc1_clk_src", 0x0af02160U, 0x2160U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_link_clk_src", 0x0af02178U, 0x2178U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_crypto_clk_src", 0x0af02194U, 0x2194U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_pixel_clk_src", 0x0af021acU, 0x21acU, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_pixel1_clk_src", 0x0af021c4U, 0x21c4U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_aux_clk_src", 0x0af021dcU, 0x21dcU, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_pixel2_clk_src", 0x0af021f4U, 0x21f4U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_link1_clk_src", 0x0af0220cU, 0x220cU, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_crypto1_clk_src", 0x0af02228U, 0x2228U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_dp_aux1_clk_src", 0x0af02240U, 0x2240U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_edp_pixel_clk_src", 0x0af02258U, 0x2258U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_edp_link_clk_src", 0x0af02270U, 0x2270U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_edp_aux_clk_src", 0x0af0228cU, 0x228cU, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_edp_gtc_clk_src", 0x0af022a4U, 0x22a4U, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_ahb_clk_src", 0x0af022bcU, 0x22bcU, 0, SM8150_REG_CMD_RCGR },
	{ "disp_cc_mdss_non_gdsc_ahb_clk", 0x0af04004U, 0x4004U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_rscc_vsync_clk", 0x0af04008U, 0x4008U, 0, SM8150_REG_CBCR },
	{ "disp_cc_mdss_rscc_ahb_clk", 0x0af0400cU, 0x400cU, 0, SM8150_REG_CBCR },
	{ "disp_cc_xo_clk", 0x0af0605cU, 0x605cU, 0, SM8150_REG_CBCR },
};

static const struct sm8150_audit_noc_port sm8150_audit_noc_ports[] = {
	{ "aggre1_noc", "qhm_qup0", NULL, NULL,
	  0x016eb000U, 0x000U, 0, 0, 0, 0, false },
	{ "aggre1_noc", "xm_emac", NULL, "20000.ethernet",
	  0x016ed000U, 0x000U, 0, 1, 0, 2, false },
	{ "aggre1_noc", "xm_ufs_mem", NULL, "1d84000.ufshc",
	  0x016e4000U, 0x000U, 2, 2, 0, 2, true },
	{ "aggre1_noc", "xm_usb3_0", NULL, "a600000.ssusb",
	  0x016e6000U, 0x000U, 4, 3, 0, 2, false },
	{ "aggre1_noc", "xm_usb3_1", NULL, "a8f8800.usb",
	  0x016e8000U, 0x000U, 6, 4, 0, 2, false },
	{ "aggre2_noc", "qhm_qdss_bam", NULL, NULL,
	  0x01735000U, 0x000U, 8, 5, 0, 0, false },
	{ "aggre2_noc", "qhm_qspi", NULL, NULL,
	  0x01739000U, 0x000U, 8, 6, 0, 0, false },
	{ "aggre2_noc", "qhm_qup1", NULL, NULL,
	  0x01736000U, 0x000U, 8, 7, 0, 0, false },
	{ "aggre2_noc", "qhm_qup2", NULL, NULL,
	  0x01737000U, 0x000U, 8, 8, 0, 0, false },
	{ "aggre2_noc", "qnm_cnoc", NULL, NULL,
	  0x01728000U, 0x000U, 8, 9, 0, 0, false },
	{ "aggre2_noc", "qxm_crypto", NULL, NULL,
	  0x01706000U, 0x000U, 8, 10, 0, 0, false },
	{ "aggre2_noc", "qxm_ipa", "IP0", "1e40000.ipa",
	  0x01708000U, 0x000U, 8, 11, 0, 0, false },
	{ "aggre2_noc", "xm_pcie3_0", NULL, "1c00000.pcie",
	  0x0172d000U, 0x000U, 8, 12, 0, 2, false },
	{ "aggre2_noc", "xm_pcie3_1", NULL, "1c08000.pcie",
	  0x01731000U, 0x000U, 10, 13, 0, 2, false },
	{ "aggre2_noc", "xm_qdss_etr", NULL, NULL,
	  0x01712000U, 0x000U, 12, 14, 0, 0, false },
	{ "aggre2_noc", "xm_sdc2", NULL, NULL,
	  0x01714000U, 0x000U, 12, 15, 0, 0, false },
	{ "aggre2_noc", "xm_sdc4", NULL, NULL,
	  0x01716000U, 0x000U, 12, 16, 0, 0, false },
	{ "compute_noc", "qnm_npu", NULL, NULL,
	  0x01724000U, 0x000U, 12, 17, 0, 0, false },
	{ "gem_noc", "acm_apps", NULL, NULL,
	  0x096ae000U, 0x000U, 12, 18, 0, 0, false },
	{ "gem_noc", "acm_apps", NULL, NULL,
	  0x096ae080U, 0x080U, 12, 18, 1, 0, false },
	{ "gem_noc", "acm_apps", NULL, NULL,
	  0x096ae100U, 0x100U, 12, 18, 2, 0, false },
	{ "gem_noc", "acm_apps", NULL, NULL,
	  0x096ae180U, 0x180U, 12, 18, 3, 0, false },
	{ "gem_noc", "acm_gpu_tcu", NULL, "2ca0000.iommu",
	  0x096b6000U, 0x000U, 12, 19, 0, 5, false },
	{ "gem_noc", "acm_sys_tcu", NULL, NULL,
	  0x096b7000U, 0x000U, 17, 20, 0, 0, false },
	{ "gem_noc", "qnm_cmpnoc", NULL, NULL,
	  0x096ad000U, 0x000U, 17, 21, 0, 0, false },
	{ "gem_noc", "qnm_cmpnoc", NULL, NULL,
	  0x096ad080U, 0x080U, 17, 21, 1, 0, false },
	{ "gem_noc", "qnm_gpu", NULL, "2ca0000.iommu",
	  0x096b4000U, 0x000U, 17, 22, 0, 5, false },
	{ "gem_noc", "qnm_gpu", NULL, "2ca0000.iommu",
	  0x096b4080U, 0x080U, 22, 22, 1, 5, false },
	{ "gem_noc", "qnm_mnoc_hf", "MM1", "ae00000.qcom,mdss_mdp",
	  0x096af000U, 0x000U, 27, 23, 0, 3, true },
	{ "gem_noc", "qnm_mnoc_hf", "MM1", "ae00000.qcom,mdss_mdp",
	  0x096af080U, 0x080U, 30, 23, 1, 3, true },
	{ "gem_noc", "qnm_mnoc_sf", "MM1", "ae00000.qcom,mdss_mdp",
	  0x096b5000U, 0x000U, 33, 24, 0, 3, true },
	{ "gem_noc", "qnm_pcie", NULL, NULL,
	  0x096b2000U, 0x000U, 36, 25, 0, 0, false },
	{ "gem_noc", "qnm_snoc_gc", NULL, NULL,
	  0x096b1000U, 0x000U, 36, 26, 0, 0, false },
	{ "gem_noc", "qnm_snoc_sf", NULL, NULL,
	  0x096b0000U, 0x000U, 36, 27, 0, 0, false },
	{ "gem_noc", "qxm_ecc", NULL, NULL,
	  0x096b3000U, 0x000U, 36, 28, 0, 0, false },
	{ "gem_noc", "qxm_ecc", NULL, NULL,
	  0x096b3080U, 0x080U, 36, 28, 1, 0, false },
	{ "mmss_noc", "qxm_camnoc_hf0", "MM1", "ac65000.isp",
	  0x0174a000U, 0x000U, 36, 29, 0, 3, false },
	{ "mmss_noc", "qxm_camnoc_hf1", "MM1", "ac65000.isp",
	  0x0174b000U, 0x000U, 39, 30, 0, 3, false },
	{ "mmss_noc", "qxm_camnoc_sf", "MM1", "ac65000.isp",
	  0x01749000U, 0x000U, 42, 31, 0, 3, true },
	{ "mmss_noc", "qxm_mdp0", "MM1", "ae00000.qcom,mdss_mdp",
	  0x0174c000U, 0x000U, 45, 32, 0, 3, true },
	{ "mmss_noc", "qxm_mdp1", "MM1", "ae00000.qcom,mdss_mdp",
	  0x0174d000U, 0x000U, 48, 33, 0, 3, true },
	{ "mmss_noc", "qxm_rot", "MM1", "ae00000.qcom,mdss_mdp",
	  0x0174e000U, 0x000U, 51, 34, 0, 3, true },
	{ "mmss_noc", "qxm_venus0", "MM1", "aa00000.video-codec",
	  0x0174f000U, 0x000U, 54, 35, 0, 3, true },
	{ "mmss_noc", "qxm_venus1", "MM1", "aa00000.video-codec",
	  0x01750000U, 0x000U, 57, 36, 0, 3, true },
	{ "mmss_noc", "qxm_venus_arm9", "MM1", "aa00000.video-codec",
	  0x01751000U, 0x000U, 60, 37, 0, 3, true },
	{ "system_noc", "qxm_pimem", NULL, NULL,
	  0x0162c000U, 0x000U, 63, 38, 0, 0, false },
	{ "system_noc", "xm_gic", NULL, NULL,
	  0x01629000U, 0x000U, 63, 39, 0, 0, false },
};

static const struct sm8150_audit_spmi_reg sm8150_audit_spmi_regs[] = {
	{ "PM8150", "smpa1", "pm8150_s1", "FTS510_HFSMPS",
	  0x1400U, 0x114U, 1, 0x48U, 1 },
	{ "PM8150", "smpa2", "pm8150_s2", "FTS510_HFSMPS",
	  0x1700U, 0x117U, 1, 0x48U, 1 },
	{ "PM8150", "smpa3", "pm8150_s3", "FTS510_HFSMPS",
	  0x1a00U, 0x11aU, 1, 0x48U, 1 },
	{ "PM8150", "smpa4", "pm8150_s4", "FTS510_HFSMPS",
	  0x1d00U, 0x11dU, 1, 0x48U, 1 },
	{ "PM8150", "smpa5", "pm8150_s5", "FTS510_HFSMPS",
	  0x2000U, 0x120U, 1, 0x48U, 1 },
	{ "PM8150", "smpa6", "pm8150_s6", "FTS510_HFSMPS",
	  0x2300U, 0x123U, 1, 0x48U, 1 },
	{ "PM8150", "smpa7", "pm8150_s7", "FTS510_HFSMPS",
	  0x2600U, 0x126U, 1, 0x48U, 1 },
	{ "PM8150", "smpa8", "pm8150_s8", "FTS510_HFSMPS",
	  0x2900U, 0x129U, 1, 0x48U, 1 },
	{ "PM8150", "smpa9", "pm8150_s9", "FTS510_HFSMPS",
	  0x2c00U, 0x12cU, 1, 0x48U, 1 },
	{ "PM8150", "smpa10", "pm8150_s10", "FTS510_HFSMPS",
	  0x2f00U, 0x12fU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa1", "pm8150_l1", "LDO510",
	  0x4000U, 0x140U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa2", "pm8150_l2", "LDO510",
	  0x4100U, 0x141U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa3", "pm8150_l3", "LDO510",
	  0x4200U, 0x142U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa4", "pm8150_l4", "LDO510",
	  0x4300U, 0x143U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa5", "pm8150_l5", "LDO510",
	  0x4400U, 0x144U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa6", "pm8150_l6", "LDO510",
	  0x4500U, 0x145U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa7", "pm8150_l7", "LDO510",
	  0x4600U, 0x146U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa8", "pm8150_l8", "LDO510",
	  0x4700U, 0x147U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa9", "pm8150_l9", "LDO510",
	  0x4800U, 0x148U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa10", "pm8150_l10", "LDO510",
	  0x4900U, 0x149U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa11", "pm8150_l11", "LDO510",
	  0x4a00U, 0x14aU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa12", "pm8150_l12", "LDO510",
	  0x4b00U, 0x14bU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa13", "pm8150_l13", "LDO510",
	  0x4c00U, 0x14cU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa14", "pm8150_l14", "LDO510",
	  0x4d00U, 0x14dU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa15", "pm8150_l15", "LDO510",
	  0x4e00U, 0x14eU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa16", "pm8150_l16", "LDO510",
	  0x4f00U, 0x14fU, 1, 0x48U, 1 },
	{ "PM8150", "ldoa17", "pm8150_l17", "LDO510",
	  0x5000U, 0x150U, 1, 0x48U, 1 },
	{ "PM8150", "ldoa18", "pm8150_l18", "LDO510",
	  0x5100U, 0x151U, 1, 0x48U, 1 },
	{ "PM8150L", "smpc1", "pm8150l_s1", "HFSMPS510",
	  0x1400U, 0x514U, 5, 0x48U, 1 },
	{ "PM8150L", "smpc2", "pm8150l_s2", "HFSMPS510",
	  0x1700U, 0x517U, 5, 0x48U, 1 },
	{ "PM8150L", "smpc3", "pm8150l_s3", "HFSMPS510",
	  0x1a00U, 0x51aU, 5, 0x48U, 1 },
	{ "PM8150L", "smpc4", "pm8150l_s4", "HFSMPS510",
	  0x1d00U, 0x51dU, 5, 0x48U, 1 },
	{ "PM8150L", "smpc5", "pm8150l_s5", "HFSMPS510",
	  0x2000U, 0x520U, 5, 0x48U, 1 },
	{ "PM8150L", "smpc6", "pm8150l_s6", "HFSMPS510",
	  0x2300U, 0x523U, 5, 0x48U, 1 },
	{ "PM8150L", "smpc7", "pm8150l_s7", "HFSMPS510",
	  0x2600U, 0x526U, 5, 0x48U, 1 },
	{ "PM8150L", "smpc8", "pm8150l_s8", "HFSMPS510",
	  0x2900U, 0x529U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc1", "pm8150l_l1", "LDO510",
	  0x4000U, 0x540U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc2", "pm8150l_l2", "LDO510",
	  0x4100U, 0x541U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc3", "pm8150l_l3", "LDO510",
	  0x4200U, 0x542U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc4", "pm8150l_l4", "LDO510",
	  0x4300U, 0x543U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc5", "pm8150l_l5", "LDO510",
	  0x4400U, 0x544U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc6", "pm8150l_l6", "LDO510",
	  0x4500U, 0x545U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc7", "pm8150l_l7", "LDO510",
	  0x4600U, 0x546U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc8", "pm8150l_l8", "LDO510",
	  0x4700U, 0x547U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc9", "pm8150l_l9", "LDO510",
	  0x4800U, 0x548U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc10", "pm8150l_l10", "LDO510",
	  0x4900U, 0x549U, 5, 0x48U, 1 },
	{ "PM8150L", "ldoc11", "pm8150l_l11", "LDO510",
	  0x4a00U, 0x54aU, 5, 0x48U, 1 },
	{ "PM8150L", "bobc1", "pm8150l_bob", "BOB510",
	  0xa000U, 0x5a0U, 5, 0x4aU, 0 },
};

static const struct sm8150_audit_spmi_clk sm8150_audit_spmi_clks[] = {
	{ "PM8150", "xob", "XO",
	  0x5000U, 0x050U, 0 },
	{ "PM8150", "lnbclka1", "BB_CLK1",
	  0x5100U, 0x051U, 0 },
	{ "PM8150", "lnbclka2", "BB_CLK2",
	  0x5200U, 0x052U, 0 },
	{ "PM8150", "lnbclka3", "BB_CLK3",
	  0x5300U, 0x053U, 0 },
	{ "PM8150", "rfclka1", "RF_CLK1",
	  0x5400U, 0x054U, 0 },
	{ "PM8150", "rfclka2", "RF_CLK2",
	  0x5500U, 0x055U, 0 },
	{ "PM8150", "rfclka3", "RF_CLK3",
	  0x5600U, 0x056U, 0 },
	{ "PM8150", "clk_dist", "CLK_DIST",
	  0x5900U, 0x059U, 0 },
	{ "PM8150", "sleep_clk1", "SLEEP_CLK1",
	  0x5a00U, 0x05aU, 0 },
	{ "PM8150", "divclka1", "DIV_CLK1",
	  0x5b00U, 0x05bU, 0 },
};

static const char * const sm8150_audit_cmddb_names[] = {
	"ACV", "ALC", "CE0", "CH0", "CN0", "CO0",
	"CO1", "IP0", "MC0", "MM0", "MM1", "MM2",
	"MM3", "QU0", "QUP0", "SH0", "SH1", "SN0",
	"SN1", "SN11", "SN2", "SN3", "SN4", "SN5",
	"SN8", "SN9", "bobc1", "clk_dist", "cx.lvl", "cx.tmr",
	"ddr.lvl", "ddr.tmr", "divclka1", "ebi.lvl", "ebi.tmr", "gfx.lvl",
	"gfx.tmr", "lcx.lvl", "lcx.tmr", "ldoa1", "ldoa10", "ldoa11",
	"ldoa12", "ldoa13", "ldoa14", "ldoa15", "ldoa16", "ldoa17",
	"ldoa18", "ldoa2", "ldoa3", "ldoa4", "ldoa5", "ldoa6",
	"ldoa7", "ldoa8", "ldoa9", "ldoc1", "ldoc10", "ldoc11",
	"ldoc2", "ldoc3", "ldoc4", "ldoc5", "ldoc6", "ldoc7",
	"ldoc8", "ldoc9", "ldof1", "ldof2", "ldof3", "ldof4",
	"ldof5", "ldof6", "ldof7", "lmx.lvl", "lmx.tmr", "lnbclka1",
	"lnbclka2", "lnbclka3", "mmcx.lvl", "mmcx.tmr", "mss.lvl", "mss.tmr",
	"mx.lvl", "mx.tmr", "rfclka1", "rfclka2", "rfclka3", "sleep_clk1",
	"smpa1", "smpa10", "smpa2", "smpa3", "smpa4", "smpa5",
	"smpa6", "smpa7", "smpa8", "smpa9", "smpc1", "smpc2",
	"smpc3", "smpc4", "smpc5", "smpc6", "smpc7", "smpc8",
	"smpf1", "smpf2", "vrm.cx", "vrm.mx", "vrm.soc", "xo.lvl",
	"xo.tmr", "xob",
};

#endif /* __QCOM_SM8150_HW_AUDIT_TABLES_H__ */
