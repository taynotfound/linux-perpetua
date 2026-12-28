// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 * MT6878 MDPSYS clocks, adapted from the MediaTek downstream gate table.
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mdp_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

#define GATE_MDP(_id, _name, _shift) \
	GATE_MTK(_id, _name, "disp0_ck", &mdp_cg_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mdp_clks[] = {
	GATE_MDP(CLK_MDP_MUTEX0, "mdp_mutex0", 0),
	GATE_MDP(CLK_MDP_APB_BUS, "mdp_apb_bus", 1),
	GATE_MDP(CLK_MDP_SMI0, "mdp_smi0", 2),
	GATE_MDP(CLK_MDP_RDMA0, "mdp_rdma0", 3),
	GATE_MDP(CLK_MDP_HDR0, "mdp_hdr0", 5),
	GATE_MDP(CLK_MDP_AAL0, "mdp_aal0", 6),
	GATE_MDP(CLK_MDP_RSZ0, "mdp_rsz0", 7),
	GATE_MDP(CLK_MDP_TDSHP0, "mdp_tdshp0", 8),
	GATE_MDP(CLK_MDP_WROT0, "mdp_wrot0", 10),
	GATE_MDP(CLK_MDP_RDMA1, "mdp_rdma1", 15),
	GATE_MDP(CLK_MDP_RSZ1, "mdp_rsz1", 19),
	GATE_MDP(CLK_MDP_WROT1, "mdp_wrot1", 22),
};

static const struct mtk_clk_desc mdp_desc = {
	.clks = mdp_clks,
	.num_clks = ARRAY_SIZE(mdp_clks),
};

static const struct of_device_id clk_mt6878_mdp_of_match[] = {
	{ .compatible = "mediatek,mt6878-mdpsys", .data = &mdp_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, clk_mt6878_mdp_of_match);

static struct platform_driver clk_mt6878_mdp_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-mdp",
		.of_match_table = clk_mt6878_mdp_of_match,
	},
};
module_platform_driver(clk_mt6878_mdp_drv);

MODULE_DESCRIPTION("MediaTek MT6878 MDPSYS clock controller driver");
MODULE_LICENSE("GPL");
