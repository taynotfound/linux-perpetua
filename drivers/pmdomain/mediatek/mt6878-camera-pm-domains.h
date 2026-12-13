/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6878 camera domains from MediaTek's mtk-scpsys-mt6878.c. */
#ifndef __PMDOMAIN_MEDIATEK_MT6878_CAMERA_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6878_CAMERA_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6878-power.h>
#include "mtk-pm-domains.h"

static const struct scpsys_domain_data mt6878_camera_domains[] = {
	[MT6878_POWER_DOMAIN_CSI_RX] = {
		.name = "csi-rx",
		.ctl_offs = 0x0e9c,
		.pwr_sta_offs = 0x0e9c,
		.pwr_sta2nd_offs = 0x0e9c,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6878_POWER_DOMAIN_CAM_VCORE] = {
		.name = "cam-vcore",
		.ctl_offs = 0x0e5c,
		.pwr_sta_offs = 0x0e5c,
		.pwr_sta2nd_offs = 0x0e5c,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(31), 0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA, BIT(9) | BIT(10), 0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6878_POWER_DOMAIN_CAM_MAIN] = {
		.name = "cam-main",
		.ctl_offs = 0x0e48,
		.pwr_sta_offs = 0x0e48,
		.pwr_sta2nd_offs = 0x0e48,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(29), 0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA, BIT(30), 0x0c14, 0x0c18, 0x0c1c),
		},
	},
};

static enum scpsys_bus_prot_block mt6878_camera_bus_prot_blocks[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_soc_data mt6878_camera_scpsys_data = {
	.domains_data = mt6878_camera_domains,
	.num_domains = ARRAY_SIZE(mt6878_camera_domains),
	.bus_prot_blocks = mt6878_camera_bus_prot_blocks,
	.num_bus_prot_blocks = ARRAY_SIZE(mt6878_camera_bus_prot_blocks),
	.type = SCPSYS_MTCMOS_TYPE_DIRECT_CTL,
};

#endif /* __PMDOMAIN_MEDIATEK_MT6878_CAMERA_PM_DOMAINS_H */
