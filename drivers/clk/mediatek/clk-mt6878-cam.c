// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 * MT6878 CAMSYS main and camera-vcore clocks, adapted from the MediaTek
 * downstream gate table (clk-mt6878-cam.c).
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs cam_m0_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs cam_m1_cg_regs = {
	.set_ofs = 0x50,
	.clr_ofs = 0x54,
	.sta_ofs = 0x4c,
};

#define GATE_CAM_M0(_id, _name, _parent, _shift) \
	GATE_MTK(_id, _name, _parent, &cam_m0_cg_regs, _shift, &mtk_clk_gate_ops_setclr)
#define GATE_CAM_M1(_id, _name, _shift) \
	GATE_MTK(_id, _name, "cam_sel", &cam_m1_cg_regs, _shift, &mtk_clk_gate_ops_setclr)

static const struct mtk_gate cam_m_clks[] = {
	GATE_CAM_M0(CLK_CAM_MAIN_LARB13, "cam_m_larb13", "cam_sel", 0),
	GATE_CAM_M0(CLK_CAM_MAIN_LARB14, "cam_m_larb14", "cam_sel", 1),
	GATE_CAM_M0(CLK_CAM_MAIN_LARB29, "cam_m_larb29", "cam_sel", 3),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM, "cam_m_cam", "cam_sel", 4),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_SUBA, "cam_m_cam_suba", "cam_sel", 5),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_SUBB, "cam_m_cam_subb", "cam_sel", 6),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_MRAW, "cam_m_cam_mraw", "cam_sel", 8),
	GATE_CAM_M0(CLK_CAM_MAIN_CAMTG, "cam_m_camtg", "camtm_sel", 9),
	GATE_CAM_M0(CLK_CAM_MAIN_SENINF, "cam_m_seninf", "cam_sel", 10),
	GATE_CAM_M0(CLK_CAM_MAIN_CAMSV_TOP, "cam_m_camsv", "cam_sel", 11),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM2MM0_GALS, "cam_m_cam2mm0_gals", "cam_sel", 16),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM2MM1_GALS, "cam_m_cam2mm1_gals", "cam_sel", 17),
	GATE_CAM_M0(CLK_CAM_MAIN_CCUSYS, "cam_m_ccusys", "ccusys_sel", 20),
	GATE_CAM_M0(CLK_CAM_MAIN_CAM_ASG, "cam_m_cam_asg", "cam_sel", 27),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_A_CON_1, "cam_m_camsv_a_con_1", 0),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_B_CON_1, "cam_m_camsv_b_con_1", 1),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_C_CON_1, "cam_m_camsv_c_con_1", 2),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_D_CON_1, "cam_m_camsv_d_con_1", 3),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_E_CON_1, "cam_m_camsv_e_con_1", 4),
	GATE_CAM_M1(CLK_CAM_MAIN_CAMSV_CON_1, "cam_m_camsv_con_1", 5),
};

/* One register; a set bit opens the gate (it disables dynamic clock gating). */
static const struct mtk_gate_regs cam_vcore_cg_regs = {
	.set_ofs = 0x2c,
	.clr_ofs = 0x2c,
	.sta_ofs = 0x2c,
};

#define GATE_CAM_VCORE(_id, _name, _shift) \
	GATE_MTK(_id, _name, "cam_sel", &cam_vcore_cg_regs, _shift, \
		 &mtk_clk_gate_ops_no_setclr_inv)

static const struct mtk_gate cam_vcore_clks[] = {
	GATE_CAM_VCORE(CLK_CAM_VCORE_C2MM0_DCM_DIS, "cam_vcore_c2mm0_dis", 0),
	/* The SMI APB clock: stock keeps it on; without it camera DMA never lands. */
	GATE_CAM_VCORE(CLK_CAM_VCORE_MM0_DCM_DIS, "cam_vcore_mm0_dis", 1),
};

static const struct mtk_clk_desc cam_m_desc = {
	.clks = cam_m_clks,
	.num_clks = ARRAY_SIZE(cam_m_clks),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc cam_vcore_desc = {
	.clks = cam_vcore_clks,
	.num_clks = ARRAY_SIZE(cam_vcore_clks),
	.need_runtime_pm = true,
};

static const struct of_device_id clk_mt6878_cam_of_match[] = {
	{ .compatible = "mediatek,mt6878-camsys-main", .data = &cam_m_desc },
	{ .compatible = "mediatek,mt6878-cam-vcore", .data = &cam_vcore_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, clk_mt6878_cam_of_match);

static struct platform_driver clk_mt6878_cam_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-cam",
		.of_match_table = clk_mt6878_cam_of_match,
	},
};
module_platform_driver(clk_mt6878_cam_drv);

MODULE_DESCRIPTION("MediaTek MT6878 camera clock controller driver");
MODULE_LICENSE("GPL");
