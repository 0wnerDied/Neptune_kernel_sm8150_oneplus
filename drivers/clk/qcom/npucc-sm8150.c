// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2017-2020, The Linux Foundation. All rights reserved. */

#include <linux/clk-provider.h>
#include <linux/interconnect.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/oneplus/sm8150.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/qcom,sm8150-npucc.h>

#include "clk-alpha-pll.h"
#include "clk-branch.h"
#include "clk-rcg.h"
#include "common.h"
#include "gdsc.h"
#include "reset.h"

enum {
	P_BI_TCXO,
	P_GPLL0_OUT_MAIN,
	P_GPLL0_OUT_MAIN_DIV,
	P_NPU_CC_PLL0_OUT_EVEN,
	P_NPU_CC_PLL1_OUT_EVEN,
	P_NPU_CC_CRC_DIV,
};

static const struct pll_vco trion_vco[] = {
	{ 249600000, 2000000000, 0 },
};

static const struct clk_div_table post_div_table_trion_even[] = {
	{ 0, 1 },
	{ 1, 2 },
	{ 3, 4 },
	{ 7, 8 },
	{ }
};

static const struct alpha_pll_config npu_cc_pll0_config = {
	.l = 0x1f,
	.alpha = 0x4000,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002267,
	.config_ctl_hi1_val = 0x00000024,
	.test_ctl_hi_val = 0x00000002,
	.user_ctl_hi_val = 0x00000805,
	.user_ctl_hi1_val = 0x000000d0,
};

static const struct alpha_pll_config npu_cc_pll0_config_sm8150_v2 = {
	.l = 0x1f,
	.alpha = 0x4000,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002267,
	.config_ctl_hi1_val = 0x00000024,
	.test_ctl_hi1_val = 0x00000020,
	.user_ctl_hi_val = 0x00000805,
	.user_ctl_hi1_val = 0x000000d0,
};

static struct clk_alpha_pll npu_cc_pll0 = {
	.offset = 0x0,
	.vco_table = trion_vco,
	.num_vco = ARRAY_SIZE(trion_vco),
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_TRION],
	.config = &npu_cc_pll0_config,
	.clkr.hw.init = CLK_HW_INIT_FW_NAME("npu_cc_pll0", "bi_tcxo",
					    &clk_alpha_pll_trion_ops, 0),
};

static struct clk_alpha_pll_postdiv npu_cc_pll0_out_even = {
	.offset = 0x0,
	.post_div_shift = 8,
	.post_div_table = post_div_table_trion_even,
	.num_post_div = ARRAY_SIZE(post_div_table_trion_even),
	.width = 4,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_TRION],
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_pll0_out_even", &npu_cc_pll0.clkr.hw,
				       &clk_alpha_pll_postdiv_trion_ops, CLK_SET_RATE_PARENT),
};

static const struct alpha_pll_config npu_cc_pll1_config = {
	.l = 0x24,
	.alpha = 0x7555,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002267,
	.config_ctl_hi1_val = 0x00000024,
	.test_ctl_hi_val = 0x00000002,
	.user_ctl_hi_val = 0x00000805,
	.user_ctl_hi1_val = 0x000000d0,
};

static const struct alpha_pll_config npu_cc_pll1_config_sm8150_v2 = {
	.l = 0x29,
	.alpha = 0xaaaa,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002267,
	.config_ctl_hi1_val = 0x00000024,
	.test_ctl_hi1_val = 0x00000020,
	.user_ctl_hi_val = 0x00000805,
	.user_ctl_hi1_val = 0x000000d0,
};

static struct clk_alpha_pll npu_cc_pll1 = {
	.offset = 0x400,
	.vco_table = trion_vco,
	.num_vco = ARRAY_SIZE(trion_vco),
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_TRION],
	.config = &npu_cc_pll1_config,
	.clkr.hw.init = CLK_HW_INIT_FW_NAME("npu_cc_pll1", "bi_tcxo",
					    &clk_alpha_pll_trion_ops, 0),
};

static struct clk_alpha_pll_postdiv npu_cc_pll1_out_even = {
	.offset = 0x400,
	.post_div_shift = 8,
	.post_div_table = post_div_table_trion_even,
	.num_post_div = ARRAY_SIZE(post_div_table_trion_even),
	.width = 4,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_TRION],
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_pll1_out_even", &npu_cc_pll1.clkr.hw,
				       &clk_alpha_pll_postdiv_trion_ops, CLK_SET_RATE_PARENT),
};

static CLK_FIXED_FACTOR_HW(npu_cc_crc_div, "npu_cc_crc_div",
			   &npu_cc_pll0_out_even.clkr.hw, 2, 1, CLK_SET_RATE_PARENT);

static const struct parent_map npu_cc_parent_map_0[] = {
	{ P_BI_TCXO, 0 },
	{ P_NPU_CC_PLL1_OUT_EVEN, 1 },
	{ P_NPU_CC_PLL0_OUT_EVEN, 2 },
	{ P_GPLL0_OUT_MAIN, 4 },
	{ P_GPLL0_OUT_MAIN_DIV, 5 },
};

static const struct clk_parent_data npu_cc_parent_data_0[] = {
	{ .hw = NULL, .fw_name = "bi_tcxo" },
	{ .hw = &npu_cc_pll1_out_even.clkr.hw },
	{ .hw = &npu_cc_pll0_out_even.clkr.hw },
	{ .hw = NULL, .fw_name = "gcc_npu_gpll0_clk_src" },
	{ .hw = NULL, .fw_name = "gcc_npu_gpll0_div_clk_src" },
};

static const struct freq_tbl ftbl_npu_cc_npu_core_clk_src[] = {
	F(19200000, P_BI_TCXO, 1, 0, 0),
	F(100000000, P_GPLL0_OUT_MAIN, 6, 0, 0),
	F(150000000, P_GPLL0_OUT_MAIN, 4, 0, 0),
	F(200000000, P_GPLL0_OUT_MAIN, 3, 0, 0),
	F(300000000, P_GPLL0_OUT_MAIN, 2, 0, 0),
	F(350000000, P_NPU_CC_PLL1_OUT_EVEN, 2, 0, 0),
	{ }
};

static const struct freq_tbl ftbl_npu_cc_npu_core_clk_src_sm8150_v2[] = {
	F(60000000, P_GPLL0_OUT_MAIN_DIV, 5, 0, 0),
	F(100000000, P_GPLL0_OUT_MAIN, 6, 0, 0),
	F(150000000, P_GPLL0_OUT_MAIN, 4, 0, 0),
	F(200000000, P_NPU_CC_PLL1_OUT_EVEN, 4, 0, 0),
	F(300000000, P_GPLL0_OUT_MAIN, 2, 0, 0),
	F(400000000, P_NPU_CC_PLL1_OUT_EVEN, 2, 0, 0),
	{ }
};

static struct clk_rcg2 npu_cc_npu_core_clk_src = {
	.cmd_rcgr = 0x1030,
	.hid_width = 5,
	.parent_map = npu_cc_parent_map_0,
	.freq_tbl = ftbl_npu_cc_npu_core_clk_src,
	.clkr.hw.init = CLK_HW_INIT_PARENTS_DATA("npu_cc_npu_core_clk_src",
						 npu_cc_parent_data_0,
						 &clk_rcg2_shared_ops, CLK_SET_RATE_PARENT),
};

static const struct parent_map npu_cc_parent_map_1[] = {
	{ P_BI_TCXO, 0 },
	{ P_NPU_CC_PLL1_OUT_EVEN, 1 },
	{ P_NPU_CC_CRC_DIV, 2 },
	{ P_GPLL0_OUT_MAIN, 4 },
	{ P_GPLL0_OUT_MAIN_DIV, 5 },
};

static const struct clk_parent_data npu_cc_parent_data_1[] = {
	{ .hw = NULL, .fw_name = "bi_tcxo" },
	{ .hw = &npu_cc_pll1_out_even.clkr.hw },
	{ .hw = &npu_cc_crc_div.hw },
	{ .hw = NULL, .fw_name = "gcc_npu_gpll0_clk_src" },
	{ .hw = NULL, .fw_name = "gcc_npu_gpll0_div_clk_src" },
};

static const struct freq_tbl ftbl_npu_cc_cal_dp_clk_src[] = {
	F(19200000, P_BI_TCXO, 1, 0, 0),
	F(300000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(350000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(400000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(600000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(715000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	{ }
};

static const struct freq_tbl ftbl_npu_cc_cal_dp_clk_src_sm8150_v2[] = {
	F(125000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(300000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(400000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(487000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(652000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(811000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	F(908000000, P_NPU_CC_CRC_DIV, 1, 0, 0),
	{ }
};

static struct clk_rcg2 npu_cc_cal_dp_clk_src = {
	.cmd_rcgr = 0x1004,
	.hid_width = 5,
	.parent_map = npu_cc_parent_map_1,
	.freq_tbl = ftbl_npu_cc_cal_dp_clk_src,
	.clkr.hw.init = CLK_HW_INIT_PARENTS_DATA("npu_cc_cal_dp_clk_src",
						 npu_cc_parent_data_1,
						 &clk_rcg2_shared_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_armwic_core_clk = {
	.halt_reg = 0x1058,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1058,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_armwic_core_clk",
				       &npu_cc_npu_core_clk_src.clkr.hw,
				       &clk_branch2_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_bto_core_clk = {
	.halt_reg = 0x1090,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1090,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_bto_core_clk",
					      &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_bwmon_clk = {
	.halt_reg = 0x1088,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1088,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_bwmon_clk",
					      &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_cal_dp_cdc_clk = {
	.halt_reg = 0x1068,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1068,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_cal_dp_cdc_clk",
				       &npu_cc_cal_dp_clk_src.clkr.hw,
				       &clk_branch2_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_cal_dp_clk = {
	.halt_reg = 0x101c,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x101c,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_cal_dp_clk",
				       &npu_cc_cal_dp_clk_src.clkr.hw,
				       &clk_branch2_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_comp_noc_axi_clk = {
	.halt_reg = 0x106c,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x106c,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_FW_NAME("npu_cc_comp_noc_axi_clk",
					    "gcc_npu_axi_clk", &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_conf_noc_ahb_clk = {
	.halt_reg = 0x1074,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1074,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_conf_noc_ahb_clk",
					      &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_npu_core_apb_clk = {
	.halt_reg = 0x1080,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1080,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_FW_NAME("npu_cc_npu_core_apb_clk",
					    "qdss_qmp_clk", &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_npu_core_atb_clk = {
	.halt_reg = 0x1078,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1078,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_FW_NAME("npu_cc_npu_core_atb_clk",
					    "gcc_npu_at_clk", &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_npu_core_clk = {
	.halt_reg = 0x1048,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1048,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_npu_core_clk",
				       &npu_cc_npu_core_clk_src.clkr.hw,
				       &clk_branch2_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_npu_core_cti_clk = {
	.halt_reg = 0x107c,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x107c,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_FW_NAME("npu_cc_npu_core_cti_clk",
					    "gcc_npu_trig_clk", &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_npu_cpc_clk = {
	.halt_reg = 0x1050,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1050,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_npu_cpc_clk",
				       &npu_cc_npu_core_clk_src.clkr.hw,
				       &clk_branch2_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_npu_cpc_timer_clk = {
	.halt_reg = 0x105c,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x105c,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_npu_cpc_timer_clk",
					      &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_perf_cnt_clk = {
	.halt_reg = 0x108c,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x108c,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_HW("npu_cc_perf_cnt_clk",
				       &npu_cc_cal_dp_clk_src.clkr.hw,
				       &clk_branch2_ops, CLK_SET_RATE_PARENT),
};

static struct clk_branch npu_cc_qtimer_core_clk = {
	.halt_reg = 0x1060,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1060,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_qtimer_core_clk",
					      &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_sleep_clk = {
	.halt_reg = 0x1064,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x1064,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_sleep_clk",
					      &clk_branch2_ops, 0),
};

static struct clk_branch npu_cc_xo_clk = {
	.halt_reg = 0x3020,
	.halt_check = BRANCH_HALT,
	.clkr.enable_reg = 0x3020,
	.clkr.enable_mask = BIT(0),
	.clkr.hw.init = CLK_HW_INIT_NO_PARENT("npu_cc_xo_clk",
					      &clk_branch2_ops,
					      CLK_IGNORE_UNUSED),
};

static struct clk_regmap *npu_cc_sm8150_clocks[] = {
	[NPU_CC_ARMWIC_CORE_CLK] = &npu_cc_armwic_core_clk.clkr,
	[NPU_CC_BTO_CORE_CLK] = &npu_cc_bto_core_clk.clkr,
	[NPU_CC_BWMON_CLK] = &npu_cc_bwmon_clk.clkr,
	[NPU_CC_CAL_DP_CDC_CLK] = &npu_cc_cal_dp_cdc_clk.clkr,
	[NPU_CC_CAL_DP_CLK] = &npu_cc_cal_dp_clk.clkr,
	[NPU_CC_CAL_DP_CLK_SRC] = &npu_cc_cal_dp_clk_src.clkr,
	[NPU_CC_COMP_NOC_AXI_CLK] = &npu_cc_comp_noc_axi_clk.clkr,
	[NPU_CC_CONF_NOC_AHB_CLK] = &npu_cc_conf_noc_ahb_clk.clkr,
	[NPU_CC_NPU_CORE_APB_CLK] = &npu_cc_npu_core_apb_clk.clkr,
	[NPU_CC_NPU_CORE_ATB_CLK] = &npu_cc_npu_core_atb_clk.clkr,
	[NPU_CC_NPU_CORE_CLK] = &npu_cc_npu_core_clk.clkr,
	[NPU_CC_NPU_CORE_CLK_SRC] = &npu_cc_npu_core_clk_src.clkr,
	[NPU_CC_NPU_CORE_CTI_CLK] = &npu_cc_npu_core_cti_clk.clkr,
	[NPU_CC_NPU_CPC_CLK] = &npu_cc_npu_cpc_clk.clkr,
	[NPU_CC_NPU_CPC_TIMER_CLK] = &npu_cc_npu_cpc_timer_clk.clkr,
	[NPU_CC_PERF_CNT_CLK] = &npu_cc_perf_cnt_clk.clkr,
	[NPU_CC_PLL0] = &npu_cc_pll0.clkr,
	[NPU_CC_PLL0_OUT_EVEN] = &npu_cc_pll0_out_even.clkr,
	[NPU_CC_PLL1] = &npu_cc_pll1.clkr,
	[NPU_CC_PLL1_OUT_EVEN] = &npu_cc_pll1_out_even.clkr,
	[NPU_CC_QTIMER_CORE_CLK] = &npu_cc_qtimer_core_clk.clkr,
	[NPU_CC_SLEEP_CLK] = &npu_cc_sleep_clk.clkr,
	[NPU_CC_XO_CLK] = &npu_cc_xo_clk.clkr,
};

static const struct qcom_reset_map npu_cc_sm8150_resets[] = {
	[NPU_CC_CAL_DP_BCR] = { 0x1000 },
	[NPU_CC_NPU_CORE_BCR] = { 0x1024 },
};

static const struct regmap_config npu_cc_sm8150_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= 0x8000,
	.fast_io	= true,
};

static int npu_cc_sm8150_core_gdsc_enable(struct gdsc *sc)
{
	qcom_branch_set_clk_en(sc->regmap, 0x3020);
	return regmap_update_bits(sc->regmap, sc->gdscr, BIT(0), 0);
}

static struct gdsc npu_core_gdsc = {
	.gdscr = 0x1028,
	.pd.name = "npu_core_gdsc",
	.pwrsts = PWRSTS_OFF_ON,
	.enable_vote = npu_cc_sm8150_core_gdsc_enable,
};

static struct gdsc *npu_cc_sm8150_gdscs[] = {
	[NPU_CORE_GDSC] = &npu_core_gdsc,
};

static struct clk_hw *npu_cc_sm8150_hws[] = {
	&npu_cc_crc_div.hw,
};

static struct clk_alpha_pll *npu_cc_sm8150_plls[] = {
	&npu_cc_pll0,
	&npu_cc_pll1,
};

static const u32 npu_cc_sm8150_critical_cbcrs[] = {
	0x3020, /* NPU_CC_XO_CLK */
};

static const struct qcom_cc_driver_data npu_cc_sm8150_data = {
	.alpha_plls = npu_cc_sm8150_plls,
	.num_alpha_plls = ARRAY_SIZE(npu_cc_sm8150_plls),
	.clk_cbcrs = npu_cc_sm8150_critical_cbcrs,
	.num_clk_cbcrs = ARRAY_SIZE(npu_cc_sm8150_critical_cbcrs),
};

static const struct qcom_cc_desc npu_cc_sm8150_desc = {
	.config = &npu_cc_sm8150_regmap_config,
	.clks = npu_cc_sm8150_clocks,
	.num_clks = ARRAY_SIZE(npu_cc_sm8150_clocks),
	.clk_hws = npu_cc_sm8150_hws,
	.num_clk_hws = ARRAY_SIZE(npu_cc_sm8150_hws),
	.resets = npu_cc_sm8150_resets,
	.num_resets = ARRAY_SIZE(npu_cc_sm8150_resets),
	.gdscs = npu_cc_sm8150_gdscs,
	.num_gdscs = ARRAY_SIZE(npu_cc_sm8150_gdscs),
	.driver_data = &npu_cc_sm8150_data,
	.use_rpm = true,
};

static int npu_cc_sm8150_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct icc_path *config;
	int ret;

	ret = oneplus_sm8150_select_iommus(dev->of_node);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot select NPU revision\n");

	if (ret == 2) {
		npu_cc_pll0.config = &npu_cc_pll0_config_sm8150_v2;
		npu_cc_pll1.config = &npu_cc_pll1_config_sm8150_v2;
		npu_cc_cal_dp_clk_src.freq_tbl = ftbl_npu_cc_cal_dp_clk_src_sm8150_v2;
		npu_cc_npu_core_clk_src.freq_tbl = ftbl_npu_cc_npu_core_clk_src_sm8150_v2;
	}

	/* The NPU core cannot vote for this register path until it exists. */
	config = devm_of_icc_get_by_index(dev, 0);
	if (IS_ERR(config))
		return dev_err_probe(dev, PTR_ERR(config), "missing configuration path\n");

	ret = icc_set_bw(config, 0, kBps_to_icc(1));
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable configuration path\n");

	ret = qcom_cc_probe(pdev, &npu_cc_sm8150_desc);
	icc_set_bw(config, 0, 0);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static const struct of_device_id npu_cc_sm8150_match_table[] = {
	{ .compatible = "qcom,sm8150-npucc" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, npu_cc_sm8150_match_table);

static struct platform_driver npu_cc_sm8150_driver = {
	.probe = npu_cc_sm8150_probe,
	.driver = {
		.name = "sm8150-npucc",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.suppress_bind_attrs = true,
		.of_match_table = npu_cc_sm8150_match_table,
	},
};
module_platform_driver(npu_cc_sm8150_driver);

MODULE_DESCRIPTION("Qualcomm SM8150 NPU clock controller");
MODULE_LICENSE("GPL");
