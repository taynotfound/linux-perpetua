/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6878 connectivity domain data from MediaTek's mtk-scpsys-mt6878.c. */
#ifndef __PMDOMAIN_MEDIATEK_MT6878_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6878_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6878-power.h>
#include "mtk-pm-domains.h"

#define MT6878_CONN_PWR_CON 0x0e04

static const struct scpsys_domain_data mt6878_domains[] = {
	[MT6878_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.ctl_offs = MT6878_CONN_PWR_CON,
		.pwr_sta_offs = MT6878_CONN_PWR_CON,
		.pwr_sta2nd_offs = MT6878_CONN_PWR_CON,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(1), 0x0c94, 0x0c98, 0x0c9c),
			BUS_PROT_WR_IGN(INFRA, BIT(12), 0x0c54, 0x0c58, 0x0c5c),
			BUS_PROT_WR_IGN(INFRA, BIT(0), 0x0c94, 0x0c98, 0x0c9c),
			BUS_PROT_WR_IGN(INFRA, BIT(8), 0x0c44, 0x0c48, 0x0c4c),
		},
	},
	[MT6878_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.ctl_offs = 0x0e18,
		.pwr_sta_offs = 0x0e18,
		.pwr_sta2nd_offs = 0x0e18,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(6), 0x0c84, 0x0c88, 0x0c8c),
		},
	},
};

static enum scpsys_bus_prot_block mt6878_bus_prot_blocks[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_soc_data mt6878_scpsys_data = {
	.domains_data = mt6878_domains,
	.num_domains = ARRAY_SIZE(mt6878_domains),
	.bus_prot_blocks = mt6878_bus_prot_blocks,
	.num_bus_prot_blocks = ARRAY_SIZE(mt6878_bus_prot_blocks),
	.type = SCPSYS_MTCMOS_TYPE_DIRECT_CTL,
};

#endif
