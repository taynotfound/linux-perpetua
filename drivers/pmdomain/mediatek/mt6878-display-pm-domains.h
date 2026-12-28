/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6878 display hierarchy from MediaTek's mtk-scpsys-mt6878.c. */
#ifndef __PMDOMAIN_MEDIATEK_MT6878_DISPLAY_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6878_DISPLAY_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6878-power.h>
#include "mtk-pm-domains.h"

static const struct scpsys_domain_data mt6878_display_domains[] = {
	[MT6878_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.ctl_offs = 0x0e70,
		.pwr_sta_offs = 0x0e70,
		.pwr_sta2nd_offs = 0x0e70,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.min_subsys_clks = 2,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_REQUIRE_OFF,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(0) | BIT(1) | BIT(18),
					0x0c14, 0x0c18, 0x0c1c),
		},
	},
};

static const struct scpsys_hwv_domain_data mt6878_display_hwv_domains[] = {
	[MT6878_POWER_DOMAIN_MM_INFRA] = {
		.name = "mm-infra",
		.set = 0x0198,
		.clr = 0x019c,
		.done = 0x141c,
		.en = 0x1410,
		.set_sta = 0x146c,
		.clr_sta = 0x1470,
		.setclr_bit = 0,
		.sta_bit = 0,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_REQUIRE_OFF,
	},
};

static const struct scpsys_domain_parent mt6878_display_parents[] = {
	{ MT6878_POWER_DOMAIN_MM_INFRA, MT6878_POWER_DOMAIN_DISP },
};

static enum scpsys_bus_prot_block mt6878_display_bus_prot_blocks[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_soc_data mt6878_display_scpsys_data = {
	.domains_data = mt6878_display_domains,
	.num_domains = ARRAY_SIZE(mt6878_display_domains),
	.hwv_domains_data = mt6878_display_hwv_domains,
	.num_hwv_domains = ARRAY_SIZE(mt6878_display_hwv_domains),
	.bus_prot_blocks = mt6878_display_bus_prot_blocks,
	.num_bus_prot_blocks = ARRAY_SIZE(mt6878_display_bus_prot_blocks),
	.type = SCPSYS_MTCMOS_TYPE_MIXED,
	.parents = mt6878_display_parents,
	.num_parents = ARRAY_SIZE(mt6878_display_parents),
};

#endif /* __PMDOMAIN_MEDIATEK_MT6878_DISPLAY_PM_DOMAINS_H */
