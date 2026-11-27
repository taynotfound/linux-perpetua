/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MTK_DSI_N4_H
#define MTK_DSI_N4_H

#include <linux/types.h>

/* MT6878 DSI0/1 fixed FIFO depth from the vendor Tetris v/16b driver. */
#define MT6878_DSI_FIFO_WORDS 1554

/*
 * Stage 57: the vendor computes the DSI FIFO/urgency thresholds from
 * mtk_drm_get_mmclk(), the MMDVFS level, and falls back to 208 MHz when no
 * level is set; it is not the DISP0 clock rate. LK's live thresholds equal
 * that 208 MHz fallback, while LK actually runs DISP0 from univpll_d4 at
 * 624 MHz, and no DISP0 parent is 208 MHz. Use the fallback as the fixed
 * threshold input; the real (faster) engine clock only makes the FIFO fill
 * sooner, so the thresholds stay conservative. Refuse an engine clock below
 * the threshold input, where they would no longer be.
 */
#define MT6878_DSI_N4_FIFO_MMCLK_HZ	208000000UL

struct drm_dsc_config;
struct videomode;

struct mtk_dsi_n4_phy {
	u32 timecon[4];
	u32 data_phy_cycle;
};

struct mtk_dsi_n4_config {
	struct mtk_dsi_n4_phy phy;
	u32 data_rate;
	u32 psctrl;
	u32 size;
	u32 hsa;
	u32 hbp;
	u32 hfp;
	u32 vsa;
	u32 vbp;
	u32 vfp;
	u32 vact;
	u32 rw_times;
	u32 preurgent;
};

struct mtk_dsi_n4_buffer {
	u32 sodi_hi;
	u32 sodi_lo;
	u32 preultra_hi;
	u32 preultra_lo;
	u32 ultra_hi;
	u32 ultra_lo;
	u32 urgent_hi;
	u32 urgent_lo;
};

int mtk_dsi_n4_build_phy(u32 data_rate, struct mtk_dsi_n4_phy *phy);
int mtk_dsi_n4_build_config(const struct videomode *vm,
			    const struct drm_dsc_config *dsc,
			    unsigned int lanes, unsigned long hs_rate,
			    struct mtk_dsi_n4_config *config);
int mtk_dsi_n4_build_buffer(u32 data_rate, unsigned long mmclk,
			    u32 sram_words, struct mtk_dsi_n4_buffer *buffer);
#endif
