/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6878 OVL0_2L -> DSC0 -> DSI0 route with the PQ chain bypassed (Stage 58).
 *
 * LK runs the vendor main path with PQ: OVL0_2L -> OVL1_2L -> OVL2_2L
 * (BG crossbars), blend crossbar 2 -> PQ-in crossbar 0 -> RSZ0 ... DITHER0 ->
 * PQ-out crossbar 0, and its MUTEX0 holds all of those engines (0x1280ffc7).
 * The native DRM path and mutex only own OVL0_2L, DSC0 and DSI0, so the route
 * must not pass through engines nothing triggers (Stage 57). This table
 * selects the vendor DRM_BYPASS_PQ hops for OVL0_2L alone:
 *   OVL_CON OVL0_2L_TO_BLEND_CROSSBAR0 -> BLEND_CROSSBAR0 to PQ0_IN_CB0 ->
 *   PQ0_IN_CB_TO_PQ_OUT_CB4 -> PQ0_OUT_CB4 to SPLIT_OUT_CB2 -> DSC0_0 ->
 *   COMP_OUT_CROSSBAR0 to DSI0
 * (vendor mtk_ddp_ovl_con/mout_en_MT6878, mtk_ddp_insert_dsc_prim_mt6878).
 * The DSC hops and the shadow/crossbar controls are unchanged from LK.
 */
#ifndef __SOC_MEDIATEK_MT6878_MMSYS_H
#define __SOC_MEDIATEK_MT6878_MMSYS_H

struct mt6878_mmsys_path_config {
	u16 offset;
	u32 mask;
	u32 value;
	u32 readback_mask;
};

#define MT6878_PATH_ALL		GENMASK(31, 0)

/*
 * LK sets its crossbar enables in both halves (0x0001_0001); the new bypass
 * hops follow the same convention. Whether an upper half is writable or a
 * read-only mirror of the active selection is not established; with the
 * shadow bypass set, either way the full readback equals the written value
 * once the route is active, so those entries are verified in full.
 *
 * 0xc28 and 0xc44 (unnamed, upper half only) are read-only mirrors of the
 * active route: on the phone they read 0 under this route and returned to
 * LK's values with LK's route, without being written (Stage 58 trial), so
 * they are not in the table. Every old LK hop is written to zero
 * explicitly, so no stale crossbar stays enabled. Order: shadow bypass first,
 * then ascending offsets.
 */
static const struct mt6878_mmsys_path_config mt6878_dsc_path[] = {
	{ 0xc00, MT6878_PATH_ALL, 0x00000001, MT6878_PATH_ALL },	/* DISPSYS_BYPASS_MUX_SHADOW */
	{ 0xc08, MT6878_PATH_ALL, 0x00000004, MT6878_PATH_ALL },	/* MMSYS_OVL_CON: OVL0_2L_TO_BLEND_CROSSBAR0 (LK 0x68) */
	{ 0xc0c, MT6878_PATH_ALL, 0x00ff0000, MT6878_PATH_ALL },	/* MMSYS_CROSSBAR_CON */
	{ 0xc10, MT6878_PATH_ALL, 0x00000000, MT6878_PATH_ALL },	/* OVL_BG_CROSSBAR0_MOUT_EN: no cascade (LK to OVL1_2L) */
	{ 0xc14, MT6878_PATH_ALL, 0x00000000, MT6878_PATH_ALL },	/* OVL_BG_CROSSBAR1_MOUT_EN: no cascade (LK to OVL2_2L) */
	{ 0xc34, MT6878_PATH_ALL, 0x00010001, MT6878_PATH_ALL },	/* OVL_BLEND_CROSSBAR0_MOUT_EN: to PQ0_IN_CB0 */
	{ 0xc3c, MT6878_PATH_ALL, 0x00000000, MT6878_PATH_ALL },	/* OVL_BLEND_CROSSBAR2_MOUT_EN: off (LK to PQ0_IN_CB0) */
	{ 0xd00, MT6878_PATH_ALL, 0x00040004, MT6878_PATH_ALL },	/* PQ_IN_CROSSBAR0_MOUT_EN: PQ0_IN_CB_TO_PQ_OUT_CB4 (LK to RSZ0) */
	{ 0xd20, MT6878_PATH_ALL, 0x00000000, MT6878_PATH_ALL },	/* PQ_OUT_CROSSBAR0_MOUT_EN: off (LK to SPLIT_OUT_CB2) */
	{ 0xd30, MT6878_PATH_ALL, 0x00020002, MT6878_PATH_ALL },	/* PQ_OUT_CROSSBAR4_MOUT_EN: PQ0_OUT_CB_TO_SPLIT_OUT_CB2 */
	{ 0xd54, MT6878_PATH_ALL, 0x00010001, MT6878_PATH_ALL },	/* SPLIT_OUT_CROSSBAR2_MOUT_EN */
	{ 0xd60, MT6878_PATH_ALL, 0x00020000, MT6878_PATH_ALL },	/* SPLIT_OUT_CROSSBAR0_SEL_IN */
	{ 0xd68, MT6878_PATH_ALL, 0x00000000, MT6878_PATH_ALL },
	{ 0xd74, MT6878_PATH_ALL, 0x00010001, MT6878_PATH_ALL },	/* COMP_OUT_CROSSBAR0_MOUT_EN */
	{ 0xd7c, MT6878_PATH_ALL, 0x00000000, MT6878_PATH_ALL },
};

#endif /* __SOC_MEDIATEK_MT6878_MMSYS_H */
