// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/units.h>

#include <video/mipi_display.h>
#include <video/videomode.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_encoder.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_dsi_n4.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DSI_START		0x00
#define DSI_START_EN		BIT(0)
#define SLEEPOUT_START		BIT(2)
#define VM_CMD_START		BIT(16)

#define DSI_INTEN		0x08

#define DSI_INTSTA		0x0c
#define LPRX_RD_RDY_INT_FLAG		BIT(0)
#define CMD_DONE_INT_FLAG		BIT(1)
#define TE_RDY_INT_FLAG			BIT(2)
#define VM_DONE_INT_FLAG		BIT(3)
#define VM_CMD_DONE_INT_FLAG		BIT(5)
#define SLEEPOUT_DONE_INT_FLAG		BIT(6)
#define SLEEPIN_ULPS_DONE_INT_FLAG	BIT(15)
#define EXT_TE_RDY_INT_FLAG		BIT(4)
#define DSI_BUSY			BIT(31)

#define DSI_TRANSFER_IRQ_FLAGS		(LPRX_RD_RDY_INT_FLAG | \
					 CMD_DONE_INT_FLAG | VM_DONE_INT_FLAG)

#define DSI_CON_CTRL		0x10
#define DSI_RESET			BIT(0)
#define DSI_EN				BIT(1)
#define DPHY_RESET			BIT(2)

#define DSI_MODE_CTRL		0x14
#define MODE				(3)
#define CMD_MODE			0
#define SYNC_PULSE_MODE			1
#define SYNC_EVENT_MODE			2
#define BURST_MODE			3
#define FRM_MODE			BIT(16)
#define MIX_MODE			BIT(17)
#define SLEEP_MODE			BIT(20)

#define DSI_TXRX_CTRL		0x18
#define VC_NUM				BIT(1)
#define LANE_NUM			GENMASK(5, 2)
#define DIS_EOT				BIT(6)
#define NULL_EN				BIT(7)
#define TE_FREERUN			BIT(8)
#define EXT_TE_EN			BIT(9)
#define EXT_TE_EDGE			BIT(10)
#define MAX_RTN_SIZE			GENMASK(15, 12)
#define HSTX_CKLP_EN			BIT(16)
/* Vendor TXRX_CTRL_FLD_REG_EXT_TE_TIME_VM; LK and vendor N4 video use 1. */
#define EXT_TE_TIME_VM			GENMASK(23, 20)

#define DSI_PSCTRL		0x1c
#define DSI_PS_WC			GENMASK(13, 0)
#define DSI_PS_SEL			GENMASK(17, 16)
#define PACKED_PS_16BIT_RGB565		0
#define PACKED_PS_18BIT_RGB666		1
#define LOOSELY_PS_24BIT_RGB666		2
#define PACKED_PS_24BIT_RGB888		3

#define DSI_VSA_NL		0x20
#define DSI_VBP_NL		0x24
#define DSI_VFP_NL		0x28
#define DSI_VACT_NL		0x2C
#define VACT_NL				GENMASK(14, 0)
#define DSI_SIZE_CON		0x38
#define DSI_HEIGHT				GENMASK(30, 16)
#define DSI_WIDTH				GENMASK(14, 0)
#define DSI_HSA_WC		0x50
#define DSI_HBP_WC		0x54
#define DSI_HFP_WC		0x58
#define HFP_HS_VB_PS_WC		GENMASK(30, 16)
#define HFP_HS_EN			BIT(31)

#define DSI_CMDQ_SIZE		0x60
#define CMDQ_SIZE			0x3f
#define CMDQ_SIZE_SEL		BIT(15)

#define DSI_HSTX_CKL_WC		0x64
#define HSTX_CKL_WC			GENMASK(15, 2)

#define DSI_RX_DATA0		0x74
#define DSI_RX_DATA1		0x78
#define DSI_RX_DATA2		0x7c
#define DSI_RX_DATA3		0x80

#define DSI_MEM_CONTI		0x90
#define DSI_WMEM_CONTI		0x3c

#define DSI_RACK		0x84
#define RACK				BIT(0)

#define DSI_TIME_CON0		0x0a0

#define DSI_PHY_LCPAT		0x100
#define DSI_PHY_LCCON		0x104
#define LC_HS_TX_EN			BIT(0)
#define LC_ULPM_EN			BIT(1)
#define LC_WAKEUP_EN			BIT(2)

#define DSI_PHY_LD0CON		0x108
#define LD0_HS_TX_EN			BIT(0)
#define LD0_ULPM_EN			BIT(1)
#define LD0_WAKEUP_EN			BIT(2)
#define LDX_ULPM_AS_L0			BIT(3)

#define DSI_PHY_TIMECON0	0x110
#define LPX				GENMASK(7, 0)
#define HS_PREP				GENMASK(15, 8)
#define HS_ZERO				GENMASK(23, 16)
#define HS_TRAIL			GENMASK(31, 24)

#define DSI_PHY_TIMECON1	0x114
#define TA_GO				GENMASK(7, 0)
#define TA_SURE				GENMASK(15, 8)
#define TA_GET				GENMASK(23, 16)
#define DA_HS_EXIT			GENMASK(31, 24)

#define DSI_PHY_TIMECON2	0x118
#define CONT_DET			GENMASK(7, 0)
#define DA_HS_SYNC			GENMASK(15, 8)
#define CLK_ZERO			GENMASK(23, 16)
#define CLK_TRAIL			GENMASK(31, 24)

#define DSI_PHY_TIMECON3	0x11c
#define CLK_HS_PREP			GENMASK(7, 0)
#define CLK_HS_POST			GENMASK(15, 8)
#define CLK_HS_EXIT			GENMASK(23, 16)

/* DSI_VM_CMD_CON */
#define VM_CMD_EN			BIT(0)
#define VM_CMD_LONG_PACKET		BIT(1)
#define VM_CMD_RGB_INTERVAL		BIT(2)
#define TS_VFP_EN			BIT(5)
#define VM_CMD_DATA0			0x208
#define VM_CMD_MAX_PAYLOAD		16
#define VM_CMD_MAX_TIMEOUTS		3

/* DSI_SHADOW_DEBUG */
#define FORCE_COMMIT			BIT(0)
#define BYPASS_SHADOW			BIT(1)

/* CMDQ related bits */
#define CONFIG				GENMASK(7, 0)
#define SHORT_PACKET			0
#define LONG_PACKET			2
#define BTA				BIT(2)
#define HSTX				BIT(3)
#define DATA_ID				GENMASK(15, 8)
#define DATA_0				GENMASK(23, 16)
#define DATA_1				GENMASK(31, 24)

/* N4 video buffer and reset controls. */
#define DSI_N4_RESERVED		0x0f0
#define DSI_N4_VDE_BLOCK_ULTRA	BIT(29)
#define DSI_N4_DEBUG_SEL		0x170
#define DSI_N4_MM_RST_SEL	BIT(10)
#define DSI_N4_BUF_CON0		0x400
#define DSI_N4_BUF_EN		BIT(0)
#define DSI_N4_BLOCK_URGENT	BIT(3)
#define DSI_N4_PREURGENT_EN	BIT(20)
#define DSI_N4_PREURGENT_MODE	BIT(21)
#define DSI_N4_BUF_CON1		0x404
#define DSI_N4_TX_BUF_RW_TIMES	0x410
#define DSI_N4_SODI_HIGH		0x414
#define DSI_N4_SODI_LOW		0x418
#define DSI_N4_PREULTRA_HIGH	0x424
#define DSI_N4_PREULTRA_LOW	0x428
#define DSI_N4_ULTRA_HIGH	0x42c
#define DSI_N4_ULTRA_LOW		0x430
#define DSI_N4_URGENT_HIGH	0x434
#define DSI_N4_URGENT_LOW	0x438
#define DSI_N4_PREURGENT_HIGH	0x43c

#define NS_TO_CYCLE(n, c)    ((n) / (c) + (((n) % (c)) ? 1 : 0))

#define MTK_DSI_HOST_IS_READ(type) \
	((type == MIPI_DSI_GENERIC_READ_REQUEST_0_PARAM) || \
	(type == MIPI_DSI_GENERIC_READ_REQUEST_1_PARAM) || \
	(type == MIPI_DSI_GENERIC_READ_REQUEST_2_PARAM) || \
	(type == MIPI_DSI_DCS_READ))

#define MTK_DSI_IS_LONG_RESP(type) \
	(((type) == MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE) || \
	((type) == MIPI_DSI_RX_DCS_LONG_READ_RESPONSE))
static bool vm_cmd_force_timeout;
module_param_named(vm_cmd_force_timeout, vm_cmd_force_timeout, bool, 0600);
MODULE_PARM_DESC(vm_cmd_force_timeout, "Skip triggering VM_CMD to test timeout recovery");

struct mtk_phy_timing {
	u32 lpx;
	u32 da_hs_prepare;
	u32 da_hs_zero;
	u32 da_hs_trail;

	u32 ta_go;
	u32 ta_sure;
	u32 ta_get;
	u32 da_hs_exit;

	u32 clk_hs_zero;
	u32 clk_hs_trail;

	u32 clk_hs_prepare;
	u32 clk_hs_post;
	u32 clk_hs_exit;
};

struct phy;

struct mtk_dsi_driver_data {
	const u32 reg_cmdq_off;
	const u32 reg_vm_cmd_off;
	const u32 reg_shadow_dbg_off;
	/* MT6878-only N4 path; no compatible enables it before graph integration. */
	bool has_n4;
	bool has_shadow_ctl;
	bool has_size_ctl;
	bool cmdq_long_packet_ctl;
	bool support_per_frame_lp;
	bool supports_vm_cmd;
};

struct mtk_dsi {
	struct device *dev;
	/* Serialize command transfers with lane ownership and power transitions. */
	struct mutex lock;
	struct mipi_dsi_host host;
	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;
	struct drm_connector *connector;
	struct phy *phy;

	void __iomem *regs;

	struct clk *engine_clk;
	struct clk *digital_clk;
	struct clk *hs_clk;

	bool panel_has_dsc;
	struct drm_dsc_config panel_dsc;
	unsigned long panel_hs_rate;
	bool active_has_dsc;
	bool pre_enable_failed;
	bool bridge_powered;
	bool n4_phy_initialized;
	bool n4_lane_failed;
	struct mtk_dsi_n4_config active_n4;
	u32 data_rate;

	unsigned long mode_flags;
	enum mipi_dsi_pixel_format format;
	unsigned int lanes;
	struct videomode vm;
	struct mtk_phy_timing phy_timing;
	int refcount;
	bool enabled;
	bool lanes_ready;
	u8 vm_cmd_timeouts;
	u8 vm_cmd_logged;
	u32 irq_data;
	/* Stage 83c: INTEN bits masked because their INTSTA bit stayed latched. */
	u32 inten_masked;
	spinlock_t inten_lock;
	wait_queue_head_t irq_wait_queue;
	const struct mtk_dsi_driver_data *driver_data;
};

struct mtk_dsi_bridge_state {
	struct drm_bridge_state base;
	bool dsc_enabled;
	struct drm_dsc_config dsc;
	struct videomode vm;
	struct mtk_dsi_n4_config n4;
};

static inline struct mtk_dsi_bridge_state *to_mtk_dsi_bridge_state(struct drm_bridge_state *s)
{
	return container_of(s, struct mtk_dsi_bridge_state, base);
}

static inline struct mtk_dsi *bridge_to_dsi(struct drm_bridge *b)
{
	return container_of(b, struct mtk_dsi, bridge);
}

static inline struct mtk_dsi *host_to_dsi(struct mipi_dsi_host *h)
{
	return container_of(h, struct mtk_dsi, host);
}

static void mtk_dsi_mask(struct mtk_dsi *dsi, u32 offset, u32 mask, u32 data)
{
	u32 temp = readl(dsi->regs + offset);

	writel((temp & ~mask) | (data & mask), dsi->regs + offset);
}

static void mtk_dsi_phy_timconfig(struct mtk_dsi *dsi)
{
	u32 timcon0, timcon1, timcon2, timcon3;
	u32 data_rate_mhz = DIV_ROUND_UP(dsi->data_rate, HZ_PER_MHZ);
	struct mtk_phy_timing *timing = &dsi->phy_timing;

	timing->lpx = (60 * data_rate_mhz / (8 * 1000)) + 1;
	timing->da_hs_prepare = (80 * data_rate_mhz + 4 * 1000) / 8000;
	timing->da_hs_zero = (170 * data_rate_mhz + 10 * 1000) / 8000 + 1 -
			     timing->da_hs_prepare;
	timing->da_hs_trail = timing->da_hs_prepare + 1;

	timing->ta_go = 4 * timing->lpx - 2;
	timing->ta_sure = timing->lpx + 2;
	timing->ta_get = 4 * timing->lpx;
	timing->da_hs_exit = 2 * timing->lpx + 1;

	timing->clk_hs_prepare = 70 * data_rate_mhz / (8 * 1000);
	timing->clk_hs_post = timing->clk_hs_prepare + 8;
	timing->clk_hs_trail = timing->clk_hs_prepare;
	timing->clk_hs_zero = timing->clk_hs_trail * 4;
	timing->clk_hs_exit = 2 * timing->clk_hs_trail;

	timcon0 = FIELD_PREP(LPX, timing->lpx) |
		  FIELD_PREP(HS_PREP, timing->da_hs_prepare) |
		  FIELD_PREP(HS_ZERO, timing->da_hs_zero) |
		  FIELD_PREP(HS_TRAIL, timing->da_hs_trail);

	timcon1 = FIELD_PREP(TA_GO, timing->ta_go) |
		  FIELD_PREP(TA_SURE, timing->ta_sure) |
		  FIELD_PREP(TA_GET, timing->ta_get) |
		  FIELD_PREP(DA_HS_EXIT, timing->da_hs_exit);

	timcon2 = FIELD_PREP(DA_HS_SYNC, 1) |
		  FIELD_PREP(CLK_ZERO, timing->clk_hs_zero) |
		  FIELD_PREP(CLK_TRAIL, timing->clk_hs_trail);

	timcon3 = FIELD_PREP(CLK_HS_PREP, timing->clk_hs_prepare) |
		  FIELD_PREP(CLK_HS_POST, timing->clk_hs_post) |
		  FIELD_PREP(CLK_HS_EXIT, timing->clk_hs_exit);

	writel(timcon0, dsi->regs + DSI_PHY_TIMECON0);
	writel(timcon1, dsi->regs + DSI_PHY_TIMECON1);
	writel(timcon2, dsi->regs + DSI_PHY_TIMECON2);
	writel(timcon3, dsi->regs + DSI_PHY_TIMECON3);
}

static void mtk_dsi_enable(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_EN, DSI_EN);
}

static void mtk_dsi_disable(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_EN, 0);
}

static void mtk_dsi_reset_engine(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_RESET, DSI_RESET);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_RESET, 0);
}

static void mtk_dsi_reset_dphy(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, DPHY_RESET);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, 0);
}

static void mtk_dsi_clk_ulp_mode_enter(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, 0);
}

static void mtk_dsi_clk_ulp_mode_leave(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_WAKEUP_EN, LC_WAKEUP_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_WAKEUP_EN, 0);
}

static void mtk_dsi_lane0_ulp_mode_enter(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_HS_TX_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, 0);
}

static void mtk_dsi_lane0_ulp_mode_leave(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_WAKEUP_EN, LD0_WAKEUP_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_WAKEUP_EN, 0);
}

static bool mtk_dsi_clk_hs_state(struct mtk_dsi *dsi)
{
	return readl(dsi->regs + DSI_PHY_LCCON) & LC_HS_TX_EN;
}

static void mtk_dsi_clk_hs_mode(struct mtk_dsi *dsi, bool enter)
{
	if (dsi->active_has_dsc)
		writel(0x55, dsi->regs + DSI_PHY_LCPAT);

	if (enter && !mtk_dsi_clk_hs_state(dsi))
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, LC_HS_TX_EN);
	else if (!enter && mtk_dsi_clk_hs_state(dsi))
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, 0);
}

static void mtk_dsi_set_mode(struct mtk_dsi *dsi)
{
	u32 vid_mode = CMD_MODE;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO) {
		if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST)
			vid_mode = BURST_MODE;
		else if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
			vid_mode = SYNC_PULSE_MODE;
		else
			vid_mode = SYNC_EVENT_MODE;
	}

	writel(vid_mode, dsi->regs + DSI_MODE_CTRL);
}

static void mtk_dsi_set_vm_cmd(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, dsi->driver_data->reg_vm_cmd_off, VM_CMD_EN, VM_CMD_EN);
	mtk_dsi_mask(dsi, dsi->driver_data->reg_vm_cmd_off, TS_VFP_EN, TS_VFP_EN);
}

static void mtk_dsi_rxtx_control(struct mtk_dsi *dsi)
{
	u32 regval, tmp_reg = 0;
	u8 i;

	/* Number of DSI lanes (max 4 lanes), each bit enables one DSI lane. */
	for (i = 0; i < dsi->lanes; i++)
		tmp_reg |= BIT(i);

	regval = FIELD_PREP(LANE_NUM, tmp_reg);

	if (dsi->mode_flags & MIPI_DSI_CLOCK_NON_CONTINUOUS)
		regval |= HSTX_CKLP_EN;

	/* Vendor N4 RX/TX control leaves DIS_EOT clear, including this panel mode. */
	if (!dsi->active_has_dsc && (dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET))
		regval |= DIS_EOT;

	/*
	 * Stage 55 parity: LK leaves TXRX_CTRL 0x0011003c on the N4 DSC video
	 * link; bit 20 is EXT_TE_TIME_VM = 1, which the vendor driver also sets.
	 */
	if (dsi->active_has_dsc)
		regval |= FIELD_PREP(EXT_TE_TIME_VM, 1);

	writel(regval, dsi->regs + DSI_TXRX_CTRL);
}

static void mtk_dsi_ps_control(struct mtk_dsi *dsi, bool config_vact)
{
	u32 dsi_buf_bpp, ps_val, ps_wc, vact_nl;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_buf_bpp = 2;
	else
		dsi_buf_bpp = 3;

	/* Word count */
	ps_wc = FIELD_PREP(DSI_PS_WC, dsi->vm.hactive * dsi_buf_bpp);
	ps_val = ps_wc;

	/* Pixel Stream type */
	switch (dsi->format) {
	default:
		fallthrough;
	case MIPI_DSI_FMT_RGB888:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_24BIT_RGB888);
		break;
	case MIPI_DSI_FMT_RGB666:
		ps_val |= FIELD_PREP(DSI_PS_SEL, LOOSELY_PS_24BIT_RGB666);
		break;
	case MIPI_DSI_FMT_RGB666_PACKED:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_18BIT_RGB666);
		break;
	case MIPI_DSI_FMT_RGB565:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_16BIT_RGB565);
		break;
	}

	if (config_vact) {
		vact_nl = FIELD_PREP(VACT_NL, dsi->vm.vactive);
		writel(vact_nl, dsi->regs + DSI_VACT_NL);
		writel(ps_wc, dsi->regs + DSI_HSTX_CKL_WC);
	}
	writel(ps_val, dsi->regs + DSI_PSCTRL);
}

static void mtk_dsi_config_vdo_timing_per_frame_lp(struct mtk_dsi *dsi)
{
	u32 horizontal_sync_active_byte;
	u32 horizontal_backporch_byte;
	u32 horizontal_frontporch_byte;
	u32 hfp_byte_adjust, v_active_adjust;
	u32 cklp_wc_min_adjust, cklp_wc_max_adjust;
	u32 dsi_tmp_buf_bpp;
	unsigned int da_hs_trail;
	unsigned int ps_wc, hs_vb_ps_wc;
	u32 v_active_roundup, hstx_cklp_wc;
	u32 hstx_cklp_wc_max, hstx_cklp_wc_min;
	struct videomode *vm = &dsi->vm;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_tmp_buf_bpp = 2;
	else
		dsi_tmp_buf_bpp = 3;

	da_hs_trail = dsi->phy_timing.da_hs_trail;
	ps_wc = vm->hactive * dsi_tmp_buf_bpp;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE) {
		horizontal_sync_active_byte =
			vm->hsync_len * dsi_tmp_buf_bpp - 10;
		horizontal_backporch_byte =
			vm->hback_porch * dsi_tmp_buf_bpp - 10;
		hfp_byte_adjust = 12;
		v_active_adjust = 32 + horizontal_sync_active_byte;
		cklp_wc_min_adjust = 12 + 2 + 4 + horizontal_sync_active_byte;
		cklp_wc_max_adjust = 20 + 6 + 4 + horizontal_sync_active_byte;
	} else {
		horizontal_sync_active_byte = vm->hsync_len * dsi_tmp_buf_bpp - 4;
		horizontal_backporch_byte = (vm->hback_porch + vm->hsync_len) *
			dsi_tmp_buf_bpp - 10;
		cklp_wc_min_adjust = 4;
		cklp_wc_max_adjust = 12 + 4 + 4;
		if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST) {
			hfp_byte_adjust = 18;
			v_active_adjust = 28;
		} else {
			hfp_byte_adjust = 12;
			v_active_adjust = 22;
		}
	}
	horizontal_frontporch_byte = vm->hfront_porch * dsi_tmp_buf_bpp - hfp_byte_adjust;
	v_active_roundup = (v_active_adjust + horizontal_backporch_byte + ps_wc +
			   horizontal_frontporch_byte) % dsi->lanes;
	if (v_active_roundup)
		horizontal_backporch_byte += dsi->lanes - v_active_roundup;
	hstx_cklp_wc_min = (DIV_ROUND_UP(cklp_wc_min_adjust, dsi->lanes) + da_hs_trail + 1)
			   * dsi->lanes / 6 - 1;
	hstx_cklp_wc_max = (DIV_ROUND_UP((cklp_wc_max_adjust + horizontal_backporch_byte +
			   ps_wc), dsi->lanes) + da_hs_trail + 1) * dsi->lanes / 6 - 1;

	hstx_cklp_wc = FIELD_PREP(HSTX_CKL_WC, (hstx_cklp_wc_min + hstx_cklp_wc_max) / 2);
	writel(hstx_cklp_wc, dsi->regs + DSI_HSTX_CKL_WC);

	hs_vb_ps_wc = ps_wc - (dsi->phy_timing.lpx + dsi->phy_timing.da_hs_exit +
		      dsi->phy_timing.da_hs_prepare + dsi->phy_timing.da_hs_zero + 2) * dsi->lanes;
	horizontal_frontporch_byte |= FIELD_PREP(HFP_HS_EN, 1) |
				      FIELD_PREP(HFP_HS_VB_PS_WC, hs_vb_ps_wc);

	writel(horizontal_sync_active_byte, dsi->regs + DSI_HSA_WC);
	writel(horizontal_backporch_byte, dsi->regs + DSI_HBP_WC);
	writel(horizontal_frontporch_byte, dsi->regs + DSI_HFP_WC);
}

static void mtk_dsi_config_vdo_timing_per_line_lp(struct mtk_dsi *dsi)
{
	u32 horizontal_sync_active_byte;
	u32 horizontal_backporch_byte;
	u32 horizontal_frontporch_byte;
	u32 horizontal_front_back_byte;
	u32 data_phy_cycles_byte;
	u32 dsi_tmp_buf_bpp, data_phy_cycles;
	u32 delta;
	struct mtk_phy_timing *timing = &dsi->phy_timing;
	struct videomode *vm = &dsi->vm;
	struct drm_device *drm = dsi->bridge.dev;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_tmp_buf_bpp = 2;
	else
		dsi_tmp_buf_bpp = 3;

	horizontal_sync_active_byte = (vm->hsync_len * dsi_tmp_buf_bpp - 10);

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
		horizontal_backporch_byte = vm->hback_porch * dsi_tmp_buf_bpp - 10;
	else
		horizontal_backporch_byte = (vm->hback_porch + vm->hsync_len) *
					    dsi_tmp_buf_bpp - 10;

	data_phy_cycles = timing->lpx + timing->da_hs_prepare +
			  timing->da_hs_zero + timing->da_hs_exit + 3;

	delta = dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST ? 18 : 12;
	delta += dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET ? 0 : 2;

	horizontal_frontporch_byte = vm->hfront_porch * dsi_tmp_buf_bpp;
	horizontal_front_back_byte = horizontal_frontporch_byte + horizontal_backporch_byte;
	data_phy_cycles_byte = data_phy_cycles * dsi->lanes + delta;

	if (horizontal_front_back_byte > data_phy_cycles_byte) {
		horizontal_frontporch_byte -= data_phy_cycles_byte *
					      horizontal_frontporch_byte /
					      horizontal_front_back_byte;

		horizontal_backporch_byte -= data_phy_cycles_byte *
					     horizontal_backporch_byte /
					     horizontal_front_back_byte;
	} else {
		drm_warn(drm, "HFP + HBP less than d-phy, FPS will under 60Hz\n");
	}

	if ((dsi->mode_flags & MIPI_DSI_HS_PKT_END_ALIGNED) &&
	    (dsi->lanes == 4)) {
		horizontal_sync_active_byte =
			roundup(horizontal_sync_active_byte, dsi->lanes) - 2;
		horizontal_frontporch_byte =
			roundup(horizontal_frontporch_byte, dsi->lanes) - 2;
		horizontal_backporch_byte =
			roundup(horizontal_backporch_byte, dsi->lanes) - 2;
		horizontal_backporch_byte -=
			(vm->hactive * dsi_tmp_buf_bpp + 2) % dsi->lanes;
	}

	writel(horizontal_sync_active_byte, dsi->regs + DSI_HSA_WC);
	writel(horizontal_backporch_byte, dsi->regs + DSI_HBP_WC);
	writel(horizontal_frontporch_byte, dsi->regs + DSI_HFP_WC);
}

static void mtk_dsi_config_vdo_timing(struct mtk_dsi *dsi)
{
	struct videomode *vm = &dsi->vm;

	writel(vm->vsync_len, dsi->regs + DSI_VSA_NL);
	writel(vm->vback_porch, dsi->regs + DSI_VBP_NL);
	writel(vm->vfront_porch, dsi->regs + DSI_VFP_NL);
	writel(vm->vactive, dsi->regs + DSI_VACT_NL);

	if (dsi->driver_data->has_size_ctl)
		writel(FIELD_PREP(DSI_HEIGHT, vm->vactive) |
			FIELD_PREP(DSI_WIDTH, vm->hactive),
			dsi->regs + DSI_SIZE_CON);

	if (dsi->driver_data->support_per_frame_lp)
		mtk_dsi_config_vdo_timing_per_frame_lp(dsi);
	else
		mtk_dsi_config_vdo_timing_per_line_lp(dsi);

	mtk_dsi_ps_control(dsi, false);
}

static void mtk_dsi_start(struct mtk_dsi *dsi)
{
	writel(0, dsi->regs + DSI_START);
	writel(1, dsi->regs + DSI_START);
}

static void mtk_dsi_stop(struct mtk_dsi *dsi)
{
	writel(0, dsi->regs + DSI_START);
}

static void mtk_dsi_set_cmd_mode(struct mtk_dsi *dsi)
{
	writel(CMD_MODE, dsi->regs + DSI_MODE_CTRL);
}

/*
 * Stage 85: DSI0 registers that LK programs and this driver never writes
 * (captured from a working 120 Hz boot). A native DISP power cycle resets
 * them to 0, after which video never starts. Restored only while they still
 * read 0, so anything the driver programmed, and every normal wake, is left
 * untouched.
 */
static const struct {
	u16 off;
	u32 val;
} mt6878_dsi_lk_regs[] = {
	{ 0x068, 0x000000c5 },
	{ 0x06c, 0x00040000 },
	{ 0x0a4, 0x000a2000 },
	{ 0x0a8, 0x00002000 },
	{ 0x0b0, 0x00000001 },
	{ 0x0f4, 0xfff00000 },
	{ 0x10c, 0x000000b8 },
	{ 0x120, 0x01241b60 },
	{ 0x124, 0xdb6db6db },
	{ 0x128, 0x00010001 },
	{ 0x12c, 0x00000001 },
	{ 0x148, 0x00040010 },
	{ 0x14c, 0x01010001 },
	{ 0x150, 0x01010001 },
	{ 0x154, 0x08100810 },
	{ 0x158, 0x00000810 },
	{ 0x15c, 0x10000000 },
	{ 0x160, 0x01000001 },
	{ 0x164, 0x00002020 },
	{ 0x168, 0x80000158 },
	{ 0x178, 0x00000c00 },
	{ 0x1c0, 0x00000600 },
	{ 0x1c4, 0x0000e6f6 },
	{ 0x1c8, 0xe0e0e0e0 },
	{ 0x1cc, 0x0000fcec },
	{ 0x1d4, 0x0228009a },
	{ 0x1d8, 0x0000ffff },
};

static void mtk_dsi_restore_lk_regs(struct mtk_dsi *dsi)
{
	unsigned int i, n = 0;

	if (!dsi->driver_data->has_n4)
		return;
	for (i = 0; i < ARRAY_SIZE(mt6878_dsi_lk_regs); i++) {
		void __iomem *reg = dsi->regs + mt6878_dsi_lk_regs[i].off;

		if (!readl(reg)) {
			writel(mt6878_dsi_lk_regs[i].val, reg);
			n++;
		}
	}
	if (n)
		dev_info(dsi->host.dev, "Stage 85: restored %u LK DSI registers\n", n);
}

static void mtk_dsi_set_interrupt_enable(struct mtk_dsi *dsi)
{
	unsigned long flags;

	/* VM_CMD_DONE is polled while video is running. */
	BUILD_BUG_ON(DSI_TRANSFER_IRQ_FLAGS & VM_CMD_DONE_INT_FLAG);

	spin_lock_irqsave(&dsi->inten_lock, flags);
	dsi->inten_masked = 0;
	writel(DSI_TRANSFER_IRQ_FLAGS, dsi->regs + DSI_INTEN);
	spin_unlock_irqrestore(&dsi->inten_lock, flags);
}

static void mtk_dsi_irq_data_set(struct mtk_dsi *dsi, u32 irq_bit)
{
	dsi->irq_data |= irq_bit;
}

static void mtk_dsi_irq_data_clear(struct mtk_dsi *dsi, u32 irq_bit)
{
	unsigned long flags;

	dsi->irq_data &= ~irq_bit;
	/* Stage 83c: a waiter is about to wait for irq_bit; re-arm it if masked. */
	spin_lock_irqsave(&dsi->inten_lock, flags);
	if (dsi->inten_masked & irq_bit) {
		dsi->inten_masked &= ~irq_bit;
		mtk_dsi_mask(dsi, DSI_INTEN, irq_bit, irq_bit);
	}
	spin_unlock_irqrestore(&dsi->inten_lock, flags);
}

static s32 mtk_dsi_wait_for_irq_done(struct mtk_dsi *dsi, u32 irq_flag,
				     unsigned int timeout)
{
	s32 ret = 0;
	unsigned long jiffies = msecs_to_jiffies(timeout);
	struct drm_device *drm = dsi->bridge.dev;

	ret = wait_event_timeout(dsi->irq_wait_queue,
				 dsi->irq_data & irq_flag, jiffies);
	if (ret == 0) {
		drm_warn(drm, "Wait DSI IRQ(0x%08x) Timeout\n", irq_flag);

		mtk_dsi_enable(dsi);
		mtk_dsi_reset_engine(dsi);
	}

	return ret;
}

static irqreturn_t mtk_dsi_irq(int irq, void *dev_id)
{
	struct mtk_dsi *dsi = dev_id;
	u32 status, tmp;

	status = readl(dsi->regs + DSI_INTSTA) & DSI_TRANSFER_IRQ_FLAGS;

	if (status) {
		/*
		 * Stage 83: DSI_BUSY stays set while video mode streams, so the
		 * old unbounded RACK loop spun forever in hard-IRQ context when
		 * CMD_DONE arrived from a command sent in video mode (CPU0 locked
		 * with IRQs off; OVL vblank, USB and SD IRQs on CPU0 were lost).
		 * Acknowledge once, and wait for idle only in command mode, bounded.
		 */
		mtk_dsi_mask(dsi, DSI_RACK, RACK, RACK);
		tmp = readl(dsi->regs + DSI_INTSTA);
		if (!(readl(dsi->regs + DSI_MODE_CTRL) & MODE)) {
			unsigned int i;

			for (i = 0; (tmp & DSI_BUSY) && i < 1000; i++) {
				udelay(1);
				mtk_dsi_mask(dsi, DSI_RACK, RACK, RACK);
				tmp = readl(dsi->regs + DSI_INTSTA);
			}
			if (tmp & DSI_BUSY)
				dev_warn_ratelimited(dsi->host.dev,
						     "DSI busy after IRQ, INTSTA %#x\n", tmp);
		}

		/* Preserve a concurrently latched video command completion. */
		if (dsi->driver_data->supports_vm_cmd)
			writel(~status, dsi->regs + DSI_INTSTA);
		else
			mtk_dsi_mask(dsi, DSI_INTSTA, status, 0);
		/*
		 * Stage 83c: in video mode with DSI_BUSY, a latched CMD_DONE does
		 * not clear, and the level IRQ re-fires (~290k/s). Mask such bits
		 * until a waiter re-arms them in mtk_dsi_irq_data_clear().
		 */
		tmp = readl(dsi->regs + DSI_INTSTA) & status;
		if (tmp) {
			spin_lock(&dsi->inten_lock);
			dsi->inten_masked |= tmp;
			mtk_dsi_mask(dsi, DSI_INTEN, tmp, 0);
			spin_unlock(&dsi->inten_lock);
			dev_info_ratelimited(dsi->host.dev,
					     "masked latched DSI IRQ %#x\n", tmp);
		}
		mtk_dsi_irq_data_set(dsi, status);
		wake_up(&dsi->irq_wait_queue);
	}

	return IRQ_HANDLED;
}

static s32 mtk_dsi_switch_to_cmd_mode(struct mtk_dsi *dsi, u8 irq_flag, u32 t)
{
	mtk_dsi_irq_data_clear(dsi, irq_flag);
	mtk_dsi_set_cmd_mode(dsi);
	struct drm_device *drm = dsi->bridge.dev;

	if (!mtk_dsi_wait_for_irq_done(dsi, irq_flag, t)) {
		drm_err(drm, "failed to switch cmd mode\n");
		return -ETIME;
	} else {
		return 0;
	}
}

/*
 * ULPS startup/shutdown run under the host mutex; polling owns these bits.
 * Keep their IRQ enables clear so the legacy IRQ path cannot consume completion.
 */
static int mtk_dsi_n4_exit_ulps(struct mtk_dsi *dsi)
{
	u32 status;
	u32 wakeup = dsi->data_rate / 8192000 + 1;
	int ret;

	mtk_dsi_rxtx_control(dsi);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, 0);
	mtk_dsi_reset_dphy(dsi);
	mtk_dsi_mask(dsi, DSI_INTEN, SLEEPOUT_DONE_INT_FLAG, 0);
	mtk_dsi_mask(dsi, DSI_INTSTA, SLEEPOUT_DONE_INT_FLAG, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LDX_ULPM_AS_L0, LDX_ULPM_AS_L0);
	mtk_dsi_mask(dsi, DSI_MODE_CTRL, SLEEP_MODE, SLEEP_MODE);
	mtk_dsi_mask(dsi, DSI_TIME_CON0, 0xffff, wakeup);
	/* Restore pre-OE and release software pad control after the host reset. */
	ret = phy_calibrate(dsi->phy);
	if (ret)
		goto out;
	mtk_dsi_mask(dsi, DSI_START, SLEEPOUT_START, 0);
	mtk_dsi_mask(dsi, DSI_START, SLEEPOUT_START, SLEEPOUT_START);
	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
				 status & SLEEPOUT_DONE_INT_FLAG, 10, 2000000);
out:
	mtk_dsi_mask(dsi, DSI_INTSTA, SLEEPOUT_DONE_INT_FLAG, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LDX_ULPM_AS_L0, 0);
	mtk_dsi_mask(dsi, DSI_MODE_CTRL, SLEEP_MODE, 0);
	mtk_dsi_mask(dsi, DSI_START, SLEEPOUT_START, 0);
	if (!ret)
		mtk_dsi_reset_engine(dsi);
	return ret;
}

static int mtk_dsi_n4_enter_ulps(struct mtk_dsi *dsi)
{
	u32 status;
	int ret;

	mtk_dsi_mask(dsi, DSI_INTEN, SLEEPIN_ULPS_DONE_INT_FLAG, 0);
	mtk_dsi_mask(dsi, DSI_INTSTA, SLEEPIN_ULPS_DONE_INT_FLAG, 0);
	mtk_dsi_clk_hs_mode(dsi, false);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LDX_ULPM_AS_L0, LDX_ULPM_AS_L0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, LD0_ULPM_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, LC_ULPM_EN);
	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
				 status & SLEEPIN_ULPS_DONE_INT_FLAG, 10, 2000000);
	mtk_dsi_mask(dsi, DSI_INTSTA, SLEEPIN_ULPS_DONE_INT_FLAG, 0);
	return ret;
}

static int mtk_dsi_lane_ready(struct mtk_dsi *dsi)
{
	int ret;

	if (dsi->active_has_dsc && dsi->n4_lane_failed)
		return -EIO;
	if (dsi->lanes_ready)
		return 0;
	if (dsi->active_has_dsc) {
		ret = mtk_dsi_n4_exit_ulps(dsi);
		if (ret) {
			dsi->n4_lane_failed = true;
			return ret;
		}
	} else {
		mtk_dsi_rxtx_control(dsi);
		usleep_range(30, 100);
		mtk_dsi_reset_dphy(dsi);
		mtk_dsi_clk_ulp_mode_leave(dsi);
		mtk_dsi_lane0_ulp_mode_leave(dsi);
		mtk_dsi_clk_hs_mode(dsi, 0);
		usleep_range(1000, 3000);
	}
	dsi->lanes_ready = true;
	return 0;
}

static void mtk_dsi_n4_phy_timconfig(struct mtk_dsi *dsi)
{
	const struct mtk_dsi_n4_phy *p = &dsi->active_n4.phy;
	struct mtk_phy_timing *t = &dsi->phy_timing;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(p->timecon); i++)
		writel(p->timecon[i], dsi->regs + DSI_PHY_TIMECON0 + 4 * i);
	t->lpx = FIELD_GET(LPX, p->timecon[0]);
	t->da_hs_prepare = FIELD_GET(HS_PREP, p->timecon[0]);
	t->da_hs_zero = FIELD_GET(HS_ZERO, p->timecon[0]);
	t->da_hs_trail = FIELD_GET(HS_TRAIL, p->timecon[0]);
	t->ta_go = FIELD_GET(TA_GO, p->timecon[1]);
	t->ta_sure = FIELD_GET(TA_SURE, p->timecon[1]);
	t->ta_get = FIELD_GET(TA_GET, p->timecon[1]);
	t->da_hs_exit = FIELD_GET(DA_HS_EXIT, p->timecon[1]);
	t->clk_hs_zero = FIELD_GET(CLK_ZERO, p->timecon[2]);
	t->clk_hs_trail = FIELD_GET(CLK_TRAIL, p->timecon[2]);
	t->clk_hs_prepare = FIELD_GET(CLK_HS_PREP, p->timecon[3]);
	t->clk_hs_post = FIELD_GET(CLK_HS_POST, p->timecon[3]);
	t->clk_hs_exit = FIELD_GET(CLK_HS_EXIT, p->timecon[3]);
}

static int mtk_dsi_n4_program(struct mtk_dsi *dsi)
{
	const struct mtk_dsi_n4_config *c = &dsi->active_n4;
	struct mtk_dsi_n4_buffer b;
	/* MT6878 vendor code uses fixed depth, not BUF_CON1 upper readback. */
	const u32 words = MT6878_DSI_FIFO_WORDS;
	/* Vendor MMDVFS fallback input, not the clock rate (see mtk_dsi_n4.h). */
	const unsigned long mmclk = MT6878_DSI_N4_FIFO_MMCLK_HZ;
	unsigned long engine = clk_get_rate(dsi->engine_clk);
	int ret;

	if (engine < mmclk) {
		dev_err(dsi->host.dev,
			"MMSYS engine clock %lu Hz is below the %lu Hz N4 FIFO threshold input\n",
			engine, mmclk);
		return -ERANGE;
	}

	ret = mtk_dsi_n4_build_buffer(c->data_rate, mmclk, words, &b);
	if (ret) {
		dev_err(dsi->host.dev, "Invalid N4 FIFO input: %lu Hz, %u SRAM words\n",
			mmclk, words);
		return ret;
	}
	mtk_dsi_mask(dsi, DSI_PSCTRL, GENMASK(19, 16) | GENMASK(14, 0), c->psctrl);
	writel(DSI_WMEM_CONTI, dsi->regs + DSI_MEM_CONTI);
	writel(c->size, dsi->regs + DSI_SIZE_CON);
	writel(c->vsa, dsi->regs + DSI_VSA_NL);
	writel(c->vbp, dsi->regs + DSI_VBP_NL);
	writel(c->vfp, dsi->regs + DSI_VFP_NL);
	writel(c->vact, dsi->regs + DSI_VACT_NL);
	writel(c->hsa, dsi->regs + DSI_HSA_WC);
	writel(c->hbp, dsi->regs + DSI_HBP_WC);
	writel(c->hfp, dsi->regs + DSI_HFP_WC);
	mtk_dsi_mask(dsi, DSI_N4_BUF_CON1, 0x7fff, 0);
	mtk_dsi_mask(dsi, DSI_N4_DEBUG_SEL, DSI_N4_MM_RST_SEL, DSI_N4_MM_RST_SEL);
	mtk_dsi_mask(dsi, DSI_N4_RESERVED, DSI_N4_VDE_BLOCK_ULTRA, 0);
	writel(b.sodi_hi, dsi->regs + DSI_N4_SODI_HIGH);
	writel(b.sodi_lo, dsi->regs + DSI_N4_SODI_LOW);
	writel(b.preultra_hi, dsi->regs + DSI_N4_PREULTRA_HIGH);
	writel(b.preultra_lo, dsi->regs + DSI_N4_PREULTRA_LOW);
	writel(b.ultra_hi, dsi->regs + DSI_N4_ULTRA_HIGH);
	writel(b.ultra_lo, dsi->regs + DSI_N4_ULTRA_LOW);
	writel(b.urgent_hi, dsi->regs + DSI_N4_URGENT_HIGH);
	writel(b.urgent_lo, dsi->regs + DSI_N4_URGENT_LOW);
	writel(c->rw_times, dsi->regs + DSI_N4_TX_BUF_RW_TIMES);
	writel(c->preurgent, dsi->regs + DSI_N4_PREURGENT_HIGH);
	mtk_dsi_mask(dsi, DSI_N4_BUF_CON0, DSI_N4_BUF_EN | DSI_N4_BLOCK_URGENT |
		     DSI_N4_PREURGENT_EN | DSI_N4_PREURGENT_MODE,
		     DSI_N4_BUF_EN | DSI_N4_PREURGENT_EN);
	return 0;
}

static int mtk_dsi_poweron(struct mtk_dsi *dsi)
{
	struct device *dev = dsi->host.dev;
	int ret;
	u32 bit_per_pixel;

	if (++dsi->refcount != 1)
		return 0;

	ret = mipi_dsi_pixel_format_to_bpp(dsi->format);
	if (ret < 0) {
		dev_err(dev, "Unknown MIPI DSI format %d\n", dsi->format);
		goto err_refcount;
	}
	bit_per_pixel = ret;

	if (dsi->active_has_dsc)
		dsi->data_rate = dsi->active_n4.data_rate;
	else
		dsi->data_rate = DIV_ROUND_UP_ULL(dsi->vm.pixelclock * bit_per_pixel,
						  dsi->lanes);

	ret = clk_set_rate(dsi->hs_clk, dsi->data_rate);
	if (ret < 0) {
		dev_err(dev, "Failed to set data rate: %d\n", ret);
		goto err_refcount;
	}

	if (dsi->active_has_dsc) {
		union phy_configure_opts opts = {
			.mipi_dphy = { .hs_clk_rate = dsi->data_rate, .lanes = dsi->lanes },
		};

		ret = phy_init(dsi->phy);
		if (ret)
			goto err_refcount;
		dsi->n4_phy_initialized = true;
		ret = phy_configure(dsi->phy, &opts);
		if (ret)
			goto err_phy_exit;
	}
	ret = phy_power_on(dsi->phy);
	if (ret)
		goto err_phy_exit;

	/* Stage 82: DSI0 is a DISP consumer; hold the domain while powered. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		dev_err(dev, "Failed to resume DISP domain: %d\n", ret);
		goto err_phy_power_off;
	}

	ret = clk_prepare_enable(dsi->engine_clk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable engine clock: %d\n", ret);
		goto err_rpm_put;
	}

	ret = clk_prepare_enable(dsi->digital_clk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable digital clock: %d\n", ret);
		goto err_disable_engine_clk;
	}

	mtk_dsi_enable(dsi);

	if (dsi->driver_data->has_shadow_ctl)
		writel(FORCE_COMMIT | BYPASS_SHADOW,
		       dsi->regs + dsi->driver_data->reg_shadow_dbg_off);

	mtk_dsi_reset_engine(dsi);
	/*
	 * LK leaves DSI0 in burst video mode (MODE_CTRL 3, START 1). Start from
	 * command mode so the panel DCS path does not wait for a VM_DONE that
	 * cannot come after the engine reset (Stage 64). Enable sets video mode.
	 */
	if (dsi->active_has_dsc) {
		mtk_dsi_stop(dsi);
		mtk_dsi_set_cmd_mode(dsi);
	}
	if (dsi->active_has_dsc)
		mtk_dsi_n4_phy_timconfig(dsi);
	else
		mtk_dsi_phy_timconfig(dsi);

	if (dsi->active_has_dsc) {
		ret = mtk_dsi_n4_program(dsi);
		if (ret)
			goto err_disable_digital_clk;
		mtk_dsi_set_vm_cmd(dsi);
	} else {
		mtk_dsi_ps_control(dsi, true);
		mtk_dsi_set_vm_cmd(dsi);
		mtk_dsi_config_vdo_timing(dsi);
	}
	mtk_dsi_restore_lk_regs(dsi);
	mtk_dsi_set_interrupt_enable(dsi);
	if (dsi->active_has_dsc)
		dsi->n4_lane_failed = false;

	return 0;
err_disable_digital_clk:
	mtk_dsi_disable(dsi);
	clk_disable_unprepare(dsi->digital_clk);
err_disable_engine_clk:
	clk_disable_unprepare(dsi->engine_clk);
err_rpm_put:
	pm_runtime_put(dev);
err_phy_power_off:
	phy_power_off(dsi->phy);
err_phy_exit:
	if (dsi->n4_phy_initialized) {
		phy_exit(dsi->phy);
		dsi->n4_phy_initialized = false;
	}
err_refcount:
	dsi->refcount--;
	return ret;
}

static void mtk_dsi_poweroff(struct mtk_dsi *dsi)
{
	if (WARN_ON(dsi->refcount == 0))
		return;

	if (--dsi->refcount != 0)
		return;

	/*
	 * mtk_dsi_stop() and mtk_dsi_start() is asymmetric, since
	 * mtk_dsi_stop() should be called after mtk_crtc_atomic_disable(),
	 * which needs irq for vblank, and mtk_dsi_stop() will disable irq.
	 * mtk_dsi_start() needs to be called in mtk_output_dsi_enable(),
	 * after dsi is fully set.
	 */
	mtk_dsi_stop(dsi);

	if (dsi->active_has_dsc) {
		if (dsi->lanes_ready) {
			mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
			if (mtk_dsi_n4_enter_ulps(dsi))
				dev_warn(dsi->host.dev, "ULPS entry timed out; isolating PHY before power-off\n");
		}
		mtk_dsi_reset_engine(dsi);
	} else {
		mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
		mtk_dsi_reset_engine(dsi);
		mtk_dsi_lane0_ulp_mode_enter(dsi);
		mtk_dsi_clk_ulp_mode_enter(dsi);
	}
	/* set the lane number as 0 to pull down mipi */
	writel(0, dsi->regs + DSI_TXRX_CTRL);

	mtk_dsi_disable(dsi);

	clk_disable_unprepare(dsi->engine_clk);
	clk_disable_unprepare(dsi->digital_clk);
	pm_runtime_put(dsi->host.dev);

	phy_power_off(dsi->phy);
	if (dsi->n4_phy_initialized) {
		phy_exit(dsi->phy);
		dsi->n4_phy_initialized = false;
	}

	dsi->lanes_ready = false;
}

static void mtk_output_dsi_enable(struct mtk_dsi *dsi)
{
	if (dsi->enabled)
		return;
	if (dsi->active_has_dsc && (!dsi->lanes_ready || dsi->pre_enable_failed ||
				    dsi->n4_lane_failed))
		return;

	mtk_dsi_set_mode(dsi);
	if (dsi->mode_flags & MIPI_DSI_MODE_LPM)
		mtk_dsi_clk_hs_mode(dsi, 1);
	mtk_dsi_start(dsi);

	dsi->vm_cmd_timeouts = 0;
	dsi->enabled = true;
}

static void mtk_output_dsi_disable(struct mtk_dsi *dsi)
{
	if (!dsi->enabled)
		return;

	dsi->enabled = false;
}

static struct drm_bridge_state *mtk_dsi_bridge_create_state(struct drm_bridge *bridge)
{
	struct mtk_dsi_bridge_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);
	__drm_atomic_helper_bridge_state_init(&state->base, bridge);
	return &state->base;
}

static struct drm_bridge_state *mtk_dsi_bridge_duplicate_state(struct drm_bridge *bridge)
{
	struct mtk_dsi_bridge_state *old, *state;

	old = to_mtk_dsi_bridge_state(drm_priv_to_bridge_state(bridge->base.state));
	state = kmemdup(old, sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;
	__drm_atomic_helper_bridge_duplicate_state(bridge, &state->base);
	return &state->base;
}

static int mtk_dsi_bridge_atomic_check(struct drm_bridge *bridge,
				       struct drm_bridge_state *bridge_state,
				       struct drm_crtc_state *crtc_state,
				       struct drm_connector_state *conn_state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	struct mtk_dsi_bridge_state *state = to_mtk_dsi_bridge_state(bridge_state);
	int ret;

	state->dsc_enabled = dsi->panel_has_dsc;
	drm_display_mode_to_videomode(&crtc_state->adjusted_mode, &state->vm);
	if (state->dsc_enabled) {
		if (!dsi->driver_data->has_n4 || dsi->format != MIPI_DSI_FMT_RGB888 ||
		    !(dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST) ||
		    !(dsi->mode_flags & MIPI_DSI_MODE_VIDEO) ||
		    (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE))
			return -EOPNOTSUPP;
		state->dsc = dsi->panel_dsc;
		ret = mtk_dsi_n4_build_config(&state->vm, &state->dsc, dsi->lanes,
					    dsi->panel_hs_rate, &state->n4);
		if (ret)
			return ret;
	}
	return mtk_crtc_set_dsc_config(crtc_state, state->dsc_enabled ? &state->dsc : NULL);
}

static int mtk_dsi_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	/* Attach the panel or bridge to the dsi bridge */
	return drm_bridge_attach(encoder, dsi->next_bridge,
				 &dsi->bridge, flags);
}

static void mtk_dsi_bridge_mode_set(struct drm_bridge *bridge,
				    const struct drm_display_mode *mode,
				    const struct drm_display_mode *adjusted)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mutex_lock(&dsi->lock);
	drm_display_mode_to_videomode(adjusted, &dsi->vm);
	mutex_unlock(&dsi->lock);
}

static void mtk_dsi_bridge_atomic_disable_locked(struct drm_bridge *bridge,
					  struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mtk_output_dsi_disable(dsi);
}

static void mtk_dsi_bridge_atomic_disable(struct drm_bridge *bridge,
					struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mutex_lock(&dsi->lock);
	mtk_dsi_bridge_atomic_disable_locked(bridge, state);
	mutex_unlock(&dsi->lock);
}

static void mtk_dsi_bridge_atomic_enable_locked(struct drm_bridge *bridge,
					 struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	if (dsi->refcount == 0)
		return;
	if (dsi->active_has_dsc && !mtk_crtc_dsc_path_ready(dsi->encoder.crtc)) {
		dsi->pre_enable_failed = true;
		if (dsi->bridge_powered) {
			mtk_dsi_poweroff(dsi);
			dsi->bridge_powered = false;
		}
		return;
	}

	mtk_output_dsi_enable(dsi);
}

static void mtk_dsi_bridge_atomic_enable(struct drm_bridge *bridge,
					struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mutex_lock(&dsi->lock);
	mtk_dsi_bridge_atomic_enable_locked(bridge, state);
	mutex_unlock(&dsi->lock);
}

static void mtk_dsi_bridge_atomic_pre_enable_locked(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	struct drm_device *drm = bridge->dev;
	struct mtk_dsi_bridge_state *new;
	int ret;

	if (dsi->bridge_powered) {
		dsi->pre_enable_failed = true;
		return;
	}

	new = to_mtk_dsi_bridge_state(drm_atomic_get_new_bridge_state(state, bridge));
	dsi->active_has_dsc = new->dsc_enabled;
	if (new->dsc_enabled) {
		dsi->active_n4 = new->n4;
		dsi->vm = new->vm;
	}
	dsi->pre_enable_failed = false;
	ret = mtk_dsi_poweron(dsi);
	if (ret < 0) {
		dsi->pre_enable_failed = true;
		drm_err(drm, "failed to power on dsi\n");
		return;
	}

	dsi->bridge_powered = true;
	ret = mtk_dsi_lane_ready(dsi);
	if (ret) {
		dsi->pre_enable_failed = true;
		drm_err(drm, "failed to release DSI lanes: %d\n", ret);
		mtk_dsi_poweroff(dsi);
		dsi->bridge_powered = false;
		return;
	}
	if (!(dsi->mode_flags & MIPI_DSI_MODE_LPM))
		mtk_dsi_clk_hs_mode(dsi, 1);
}

static void mtk_dsi_bridge_atomic_pre_enable(struct drm_bridge *bridge,
					struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mutex_lock(&dsi->lock);
	mtk_dsi_bridge_atomic_pre_enable_locked(bridge, state);
	mutex_unlock(&dsi->lock);
}

static void mtk_dsi_bridge_atomic_post_disable_locked(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	if (dsi->bridge_powered) {
		mtk_dsi_poweroff(dsi);
		dsi->bridge_powered = false;
	}
}

static void mtk_dsi_bridge_atomic_post_disable(struct drm_bridge *bridge,
					struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mutex_lock(&dsi->lock);
	mtk_dsi_bridge_atomic_post_disable_locked(bridge, state);
	mutex_unlock(&dsi->lock);
}

static enum drm_mode_status
mtk_dsi_bridge_mode_valid(struct drm_bridge *bridge,
			  const struct drm_display_info *info,
			  const struct drm_display_mode *mode)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	int bpp;

	if (dsi->panel_has_dsc) {
		struct mtk_dsi_n4_config config;
		struct videomode vm;

		if (!dsi->driver_data->has_n4)
			return MODE_BAD;
		drm_display_mode_to_videomode(mode, &vm);
		return mtk_dsi_n4_build_config(&vm, &dsi->panel_dsc, dsi->lanes,
					       dsi->panel_hs_rate, &config) ? MODE_BAD : MODE_OK;
	}

	bpp = mipi_dsi_pixel_format_to_bpp(dsi->format);
	if (bpp < 0)
		return MODE_ERROR;

	if (mode->clock * bpp / dsi->lanes > 1500000)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static const struct drm_bridge_funcs mtk_dsi_bridge_funcs = {
	.attach = mtk_dsi_bridge_attach,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_disable = mtk_dsi_bridge_atomic_disable,
	.atomic_duplicate_state = mtk_dsi_bridge_duplicate_state,
	.atomic_enable = mtk_dsi_bridge_atomic_enable,
	.atomic_pre_enable = mtk_dsi_bridge_atomic_pre_enable,
	.atomic_post_disable = mtk_dsi_bridge_atomic_post_disable,
	.atomic_create_state = mtk_dsi_bridge_create_state,
	.atomic_check = mtk_dsi_bridge_atomic_check,
	.mode_valid = mtk_dsi_bridge_mode_valid,
	.mode_set = mtk_dsi_bridge_mode_set,
};

int mtk_dsi_ddp_start_checked(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&dsi->lock);
	if (dsi->pre_enable_failed ||
	    (dsi->panel_has_dsc && (!dsi->active_has_dsc || !dsi->lanes_ready ||
				  dsi->n4_lane_failed || !dsi->refcount)))
		ret = -EIO;
	else
		ret = mtk_dsi_poweron(dsi);
	mutex_unlock(&dsi->lock);
	return ret;
}

static void mtk_dsi_ddp_start_locked(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (!dsi->pre_enable_failed)
		mtk_dsi_poweron(dsi);
}

void mtk_dsi_ddp_start(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	mutex_lock(&dsi->lock);
	mtk_dsi_ddp_start_locked(dev);
	mutex_unlock(&dsi->lock);
}

static void mtk_dsi_ddp_stop_locked(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (dsi->refcount)
		mtk_dsi_poweroff(dsi);
}

void mtk_dsi_ddp_stop(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	mutex_lock(&dsi->lock);
	mtk_dsi_ddp_stop_locked(dev);
	mutex_unlock(&dsi->lock);
}

static const struct drm_encoder_funcs mtk_dsi_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int mtk_dsi_encoder_init(struct drm_device *drm, struct mtk_dsi *dsi)
{
	int ret;

	ret = drm_encoder_init(drm, &dsi->encoder, &mtk_dsi_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret) {
		drm_err(drm, "Failed to encoder init to drm\n");
		return ret;
	}

	ret = mtk_find_possible_crtcs(drm, dsi->host.dev);
	if (ret < 0)
		goto err_cleanup_encoder;
	dsi->encoder.possible_crtcs = ret;

	ret = drm_bridge_attach(&dsi->encoder, &dsi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		goto err_cleanup_encoder;

	dsi->connector = drm_bridge_connector_init(drm, &dsi->encoder);
	if (IS_ERR(dsi->connector)) {
		drm_err(drm, "Unable to create bridge connector\n");
		ret = PTR_ERR(dsi->connector);
		goto err_cleanup_encoder;
	}

	return 0;

err_cleanup_encoder:
	drm_encoder_cleanup(&dsi->encoder);
	return ret;
}

unsigned int mtk_dsi_encoder_index(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);
	unsigned int encoder_index = drm_encoder_index(&dsi->encoder);

	dev_dbg(dev, "encoder index:%d\n", encoder_index);
	return encoder_index;
}

static int mtk_dsi_bind(struct device *dev, struct device *master, void *data)
{
	int ret;
	struct drm_device *drm = data;
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	ret = mtk_dsi_encoder_init(drm, dsi);
	if (ret)
		return ret;

	return device_reset_optional(dev);
}

static void mtk_dsi_unbind(struct device *dev, struct device *master,
			   void *data)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	drm_encoder_cleanup(&dsi->encoder);
}

static const struct component_ops mtk_dsi_component_ops = {
	.bind = mtk_dsi_bind,
	.unbind = mtk_dsi_unbind,
};

static int mtk_dsi_host_attach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	struct device *dev = host->dev;
	struct drm_device *drm = dsi->bridge.dev;
	int ret;

	if (!device->lanes || device->lanes > 4)
		return -EINVAL;
	dsi->panel_has_dsc = !!device->dsc;
	if (device->dsc)
		dsi->panel_dsc = *device->dsc;
	dsi->panel_hs_rate = device->hs_rate;
	dsi->lanes = device->lanes;
	dsi->format = device->format;
	dsi->mode_flags = device->mode_flags;
	dsi->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 1, 0);
	if (IS_ERR(dsi->next_bridge)) {
		ret = PTR_ERR(dsi->next_bridge);
		if (ret == -EPROBE_DEFER)
			return ret;

		/* Old devicetree has only one endpoint */
		dsi->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
		if (IS_ERR(dsi->next_bridge))
			return PTR_ERR(dsi->next_bridge);
	}

	drm_bridge_add(&dsi->bridge);

	ret = component_add(host->dev, &mtk_dsi_component_ops);
	if (ret) {
		drm_err(drm, "failed to add dsi_host component: %d\n", ret);
		drm_bridge_remove(&dsi->bridge);
		return ret;
	}

	return 0;
}

static int mtk_dsi_host_detach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mtk_dsi *dsi = host_to_dsi(host);

	component_del(host->dev, &mtk_dsi_component_ops);
	drm_bridge_remove(&dsi->bridge);
	return 0;
}

static void mtk_dsi_wait_for_idle(struct mtk_dsi *dsi)
{
	int ret;
	u32 val;
	struct drm_device *drm = dsi->bridge.dev;

	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, val, !(val & DSI_BUSY),
				 4, 2000000);
	if (ret) {
		drm_warn(drm, "polling dsi wait not busy timeout!\n");

		mtk_dsi_enable(dsi);
		mtk_dsi_reset_engine(dsi);
	}
}

static u32 mtk_dsi_recv_cnt(u8 type, u8 *read_data)
{
	switch (type) {
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		return 1;
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		return 2;
	case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
	case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		return read_data[1] + read_data[2] * 16;
	case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
		DRM_INFO("type is 0x02, try again\n");
		break;
	default:
		DRM_INFO("type(0x%x) not recognized\n", type);
		break;
	}

	return 0;
}

static void mtk_dsi_cmdq(struct mtk_dsi *dsi, const struct mipi_dsi_msg *msg)
{
	const char *tx_buf = msg->tx_buf;
	u8 config, cmdq_size, cmdq_off, type = msg->type;
	u32 reg_val, cmdq_mask, i;
	u32 reg_cmdq_off = dsi->driver_data->reg_cmdq_off;

	if (MTK_DSI_HOST_IS_READ(type))
		config = BTA;
	else
		config = (msg->tx_len > 2) ? LONG_PACKET : SHORT_PACKET;

	if (!(msg->flags & MIPI_DSI_MSG_USE_LPM))
		config |= HSTX;

	if (msg->tx_len > 2) {
		cmdq_size = 1 + (msg->tx_len + 3) / 4;
		cmdq_off = 4;
		cmdq_mask = CONFIG | DATA_ID | DATA_0 | DATA_1;
		reg_val = (msg->tx_len << 16) | (type << 8) | config;
	} else {
		cmdq_size = 1;
		cmdq_off = 2;
		cmdq_mask = CONFIG | DATA_ID;
		reg_val = (type << 8) | config;
	}

	for (i = 0; i < msg->tx_len; i++)
		mtk_dsi_mask(dsi, (reg_cmdq_off + cmdq_off + i) & (~0x3U),
			     (0xffUL << (((i + cmdq_off) & 3U) * 8U)),
			     tx_buf[i] << (((i + cmdq_off) & 3U) * 8U));

	mtk_dsi_mask(dsi, reg_cmdq_off, cmdq_mask, reg_val);
	mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE, cmdq_size);
	if (dsi->driver_data->cmdq_long_packet_ctl) {
		/* Disable setting cmdq_size automatically for long packets */
		mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE_SEL, CMDQ_SIZE_SEL);
	}
}

static ssize_t mtk_dsi_host_send_cmd(struct mtk_dsi *dsi,
				     const struct mipi_dsi_msg *msg, u8 flag)
{
	mtk_dsi_wait_for_idle(dsi);
	mtk_dsi_irq_data_clear(dsi, flag);
	mtk_dsi_cmdq(dsi, msg);
	mtk_dsi_start(dsi);

	if (!mtk_dsi_wait_for_irq_done(dsi, flag, 2000))
		return -ETIME;
	else
		return 0;
}

static const char *mtk_dsi_vm_cmd_fallback_reason(struct mtk_dsi *dsi,
						  const struct mipi_dsi_msg *msg)
{
	if (dsi->vm_cmd_timeouts >= VM_CMD_MAX_TIMEOUTS)
		return "queue disabled";
	if (!dsi->enabled || !dsi->bridge_powered || !dsi->lanes_ready ||
	    !dsi->active_has_dsc || !(readl(dsi->regs + DSI_START) & DSI_START_EN))
		return "no active DSC video stream";
	if (MTK_DSI_HOST_IS_READ(msg->type) || msg->rx_len)
		return "read";
	if (msg->flags & (MIPI_DSI_MSG_USE_LPM | MIPI_DSI_MSG_REQ_ACK))
		return "LP or ACK requested";
	if (!(msg->flags & MIPI_DSI_MSG_VIDEO_CMD))
		return "command mode requested";
	if (!msg->tx_buf || !msg->tx_len || msg->tx_len > VM_CMD_MAX_PAYLOAD)
		return "payload length";
	if (msg->channel)
		return "virtual channel";

	switch (msg->type) {
	case MIPI_DSI_DCS_SHORT_WRITE:
	case MIPI_DSI_GENERIC_SHORT_WRITE_1_PARAM:
		return msg->tx_len == 1 ? NULL : "short packet length";
	case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
	case MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM:
		return msg->tx_len == 2 ? NULL : "short packet length";
	case MIPI_DSI_DCS_LONG_WRITE:
	case MIPI_DSI_GENERIC_LONG_WRITE:
		return NULL;
	default:
		return "packet type";
	}
}

static void mtk_dsi_vm_cmd_finish(struct mtk_dsi *dsi)
{
	/* INTSTA is write-zero-to-clear. Preserve all other status bits. */
	writel(~(u32)VM_CMD_DONE_INT_FLAG, dsi->regs + DSI_INTSTA);
	writel(VM_CMD_EN | TS_VFP_EN, dsi->regs + dsi->driver_data->reg_vm_cmd_off);
}

static int mtk_dsi_host_send_vm_cmd(struct mtk_dsi *dsi,
				    const struct mipi_dsi_msg *msg)
{
	static const char fmt[] =
		"VM_CMD type=%#x len=%zu cmd=%#x clear=%#x start=%#x done=%#x time=%lld us\n";
	struct mipi_dsi_packet packet;
	const u8 *payload;
	unsigned int i, j;
	u32 control, after_clear, after_start, status;
	ktime_t start;
	s64 elapsed;
	int ret;

	lockdep_assert_held(&dsi->lock);
	ret = mipi_dsi_create_packet(&packet, msg);
	if (ret)
		return ret;

	/* The host mutex also serializes video start/stop and power changes. */
	mtk_dsi_mask(dsi, DSI_START, VM_CMD_START, 0);
	writel(~(u32)VM_CMD_DONE_INT_FLAG, dsi->regs + DSI_INTSTA);
	after_clear = readl(dsi->regs + DSI_INTSTA);
	if (after_clear & VM_CMD_DONE_INT_FLAG) {
		dsi->vm_cmd_timeouts = VM_CMD_MAX_TIMEOUTS;
		dev_warn(dsi->dev, "VM_CMD status %#x did not clear; disabling queue\n",
			 after_clear);
		mtk_dsi_vm_cmd_finish(dsi);
		return -EIO;
	}

	control = VM_CMD_EN | VM_CMD_RGB_INTERVAL | TS_VFP_EN |
		  ((u32)packet.header[0] << 8) | ((u32)packet.header[1] << 16) |
		  ((u32)packet.header[2] << 24);
	payload = packet.payload;
	if (mipi_dsi_packet_format_is_long(msg->type)) {
		control |= VM_CMD_LONG_PACKET;
		for (i = 0; i < packet.payload_length; i += sizeof(u32)) {
			u32 word = 0;

			for (j = 0; j < sizeof(word) && i + j < packet.payload_length; j++)
				word |= (u32)payload[i + j] << (j * 8);
			writel(word, dsi->regs + VM_CMD_DATA0 + i);
		}
	}
	writel(control, dsi->regs + dsi->driver_data->reg_vm_cmd_off);

	start = ktime_get();
	if (!READ_ONCE(vm_cmd_force_timeout))
		mtk_dsi_mask(dsi, DSI_START, VM_CMD_START, VM_CMD_START);
	after_start = readl(dsi->regs + DSI_INTSTA);
	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
				 status & VM_CMD_DONE_INT_FLAG, 150, 50000);
	mtk_dsi_mask(dsi, DSI_START, VM_CMD_START, 0);
	if (ret)
		/* Keep the packet intact for one more frame in case it completes. */
		ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
					 status & VM_CMD_DONE_INT_FLAG, 150, 17000);
	elapsed = ktime_us_delta(ktime_get(), start);

	if (dsi->vm_cmd_logged < 20) {
		dsi->vm_cmd_logged++;
		dev_info(dsi->dev, fmt, msg->type, msg->tx_len,
			 ((const u8 *)msg->tx_buf)[0], after_clear, after_start, status, elapsed);
	} else {
		dev_dbg_ratelimited(dsi->dev, fmt, msg->type, msg->tx_len,
				    ((const u8 *)msg->tx_buf)[0], after_clear,
				    after_start, status, elapsed);
	}

	if (ret)
		/* The fallback checks the latched bit again after video stops. */
		return ret;

	if ((after_start & VM_CMD_DONE_INT_FLAG) || elapsed < 5) {
		dsi->vm_cmd_timeouts = VM_CMD_MAX_TIMEOUTS;
		dev_warn(dsi->dev, "VM_CMD completed too early; disabling queue\n");
	} else {
		dsi->vm_cmd_timeouts = 0;
		if (elapsed > 17000)
			dev_warn_ratelimited(dsi->dev, "VM_CMD took %lld us\n", elapsed);
	}
	mtk_dsi_vm_cmd_finish(dsi);
	return 0;
}

static ssize_t mtk_dsi_host_transfer_locked(struct mipi_dsi_host *host,
				     const struct mipi_dsi_msg *msg)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	struct drm_device *drm = dsi->bridge.dev;
	ssize_t recv_cnt;
	u8 read_data[16];
	void *src_addr;
	u8 irq_flag = CMD_DONE_INT_FLAG;
	bool vm_cmd_pending = false;
	u32 dsi_mode;
	int ret, i;

	if (dsi->active_has_dsc && (!dsi->refcount || dsi->pre_enable_failed ||
				    dsi->n4_lane_failed))
		return -EIO;

	dsi_mode = readl(dsi->regs + DSI_MODE_CTRL);
	if (dsi_mode & MODE) {
		if (dsi->driver_data->supports_vm_cmd) {
			const char *reason = mtk_dsi_vm_cmd_fallback_reason(dsi, msg);

			if (!reason) {
				ret = mtk_dsi_host_send_vm_cmd(dsi, msg);
				if (!ret)
					return 0;
				vm_cmd_pending = ret == -ETIMEDOUT;
				reason = vm_cmd_pending ? "timeout" : "queue error";
			}
			dev_dbg_ratelimited(dsi->dev, "VM_CMD fallback: %s\n", reason);
		}

		mtk_dsi_stop(dsi);
		ret = mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
		if (vm_cmd_pending) {
			bool sent = readl(dsi->regs + DSI_INTSTA) & VM_CMD_DONE_INT_FLAG;

			mtk_dsi_vm_cmd_finish(dsi);
			if (sent) {
				dsi->vm_cmd_timeouts = 0;
				dev_warn_ratelimited(dsi->dev, "VM_CMD completed during video stop\n");
				recv_cnt = 0;
				goto restore_dsi_mode;
			}
			if (++dsi->vm_cmd_timeouts == VM_CMD_MAX_TIMEOUTS)
				dev_warn(dsi->dev, "VM_CMD timed out three times; disabling queue\n");
			/*
			 * Retry only writes the panel opted in as repeatable.
			 * Sleep and display power commands never use the queue.
			 */
		}
		if (ret)
			goto restore_dsi_mode;
	}

	if (MTK_DSI_HOST_IS_READ(msg->type))
		irq_flag |= LPRX_RD_RDY_INT_FLAG;

	ret = mtk_dsi_lane_ready(dsi);
	if (ret)
		goto restore_dsi_mode;

	ret = mtk_dsi_host_send_cmd(dsi, msg, irq_flag);
	if (ret)
		goto restore_dsi_mode;

	if (!MTK_DSI_HOST_IS_READ(msg->type)) {
		recv_cnt = msg->tx_len;
		goto restore_dsi_mode;
	}

	if (!msg->rx_buf) {
		drm_err(drm, "dsi receive buffer size may be NULL\n");
		ret = -EINVAL;
		goto restore_dsi_mode;
	}

	for (i = 0; i < 16; i++)
		*(read_data + i) = readb(dsi->regs + DSI_RX_DATA0 + i);

	recv_cnt = mtk_dsi_recv_cnt(read_data[0], read_data);

	if (MTK_DSI_IS_LONG_RESP(read_data[0]))
		src_addr = &read_data[4];
	else
		src_addr = &read_data[1];

	if (recv_cnt > 10)
		recv_cnt = 10;

	if (recv_cnt > msg->rx_len)
		recv_cnt = msg->rx_len;

	if (recv_cnt)
		memcpy(msg->rx_buf, src_addr, recv_cnt);

	drm_info(drm, "dsi get %zd byte data from the panel address(0x%x)\n",
		 recv_cnt, *((u8 *)(msg->tx_buf)));

restore_dsi_mode:
	if ((dsi_mode & MODE) && (!dsi->active_has_dsc || dsi->lanes_ready)) {
		mtk_dsi_set_mode(dsi);
		mtk_dsi_start(dsi);
	}

	return ret < 0 ? ret : recv_cnt;
}

static ssize_t mtk_dsi_host_transfer(struct mipi_dsi_host *host,
				     const struct mipi_dsi_msg *msg)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	ssize_t ret;

	mutex_lock(&dsi->lock);
	ret = mtk_dsi_host_transfer_locked(host, msg);
	mutex_unlock(&dsi->lock);
	return ret;
}

static const struct mipi_dsi_host_ops mtk_dsi_ops = {
	.attach = mtk_dsi_host_attach,
	.detach = mtk_dsi_host_detach,
	.transfer = mtk_dsi_host_transfer,
};

static int mtk_dsi_probe(struct platform_device *pdev)
{
	struct mtk_dsi *dsi;
	struct device *dev = &pdev->dev;
	int irq_num;
	int ret;

	dsi = devm_drm_bridge_alloc(dev, struct mtk_dsi, bridge,
				    &mtk_dsi_bridge_funcs);
	if (IS_ERR(dsi))
		return PTR_ERR(dsi);

	mutex_init(&dsi->lock);
	spin_lock_init(&dsi->inten_lock);
	dsi->driver_data = of_device_get_match_data(dev);

	dsi->engine_clk = devm_clk_get(dev, "engine");
	if (IS_ERR(dsi->engine_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->engine_clk),
				     "Failed to get engine clock\n");


	dsi->digital_clk = devm_clk_get(dev, "digital");
	if (IS_ERR(dsi->digital_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->digital_clk),
				     "Failed to get digital clock\n");

	dsi->hs_clk = devm_clk_get(dev, "hs");
	if (IS_ERR(dsi->hs_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->hs_clk), "Failed to get hs clock\n");

	dsi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsi->regs))
		return dev_err_probe(dev, PTR_ERR(dsi->regs), "Failed to ioremap memory\n");

	dsi->phy = devm_phy_get(dev, "dphy");
	if (IS_ERR(dsi->phy))
		return dev_err_probe(dev, PTR_ERR(dsi->phy), "Failed to get MIPI-DPHY\n");

	irq_num = platform_get_irq(pdev, 0);
	if (irq_num < 0)
		return irq_num;

	dsi->host.ops = &mtk_dsi_ops;
	dsi->host.dev = dev;

	init_waitqueue_head(&dsi->irq_wait_queue);

	platform_set_drvdata(pdev, dsi);

	/* Stage 82: runtime PM lets the DISP domain power off when DSI is idle. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable runtime PM\n");

	/*
	 * Request the IRQ before registering the host: registration probes the
	 * panel, which can bind DRM and run the first modeset synchronously, and
	 * its DCS waits need CMD_DONE/VM_DONE delivered (Stage 76).
	 */
	ret = devm_request_irq(&pdev->dev, irq_num, mtk_dsi_irq,
			       IRQF_TRIGGER_NONE, dev_name(&pdev->dev), dsi);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to request DSI irq\n");

	ret = mipi_dsi_host_register(&dsi->host);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to register DSI host\n");


	dsi->bridge.of_node = dev->of_node;
	dsi->bridge.type = DRM_MODE_CONNECTOR_DSI;

	return 0;
}

static void mtk_dsi_remove(struct platform_device *pdev)
{
	struct mtk_dsi *dsi = platform_get_drvdata(pdev);

	mutex_lock(&dsi->lock);
	mtk_output_dsi_disable(dsi);
	mutex_unlock(&dsi->lock);
	mipi_dsi_host_unregister(&dsi->host);
}

static const struct mtk_dsi_driver_data mt8173_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190
};

static const struct mtk_dsi_driver_data mt2701_dsi_driver_data = {
	.reg_cmdq_off = 0x180,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190
};

static const struct mtk_dsi_driver_data mt8183_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt8186_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt8188_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
	.cmdq_long_packet_ctl = true,
	.support_per_frame_lp = true,
};

/*
 * MT6878: MT8186 register layout (shadow control at 0xc00, as the vendor
 * reg_shadow_ofs); D-PHY video mode with DSC and the N4 buffer path.
 */
static const struct mtk_dsi_driver_data mt6878_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
	.cmdq_long_packet_ctl = true,
	.has_n4 = true,
	.supports_vm_cmd = true,
};

static const struct of_device_id mtk_dsi_of_match[] = {
	{ .compatible = "mediatek,mt2701-dsi", .data = &mt2701_dsi_driver_data },
	{ .compatible = "mediatek,mt8167-dsi", .data = &mt2701_dsi_driver_data },
	{ .compatible = "mediatek,mt8173-dsi", .data = &mt8173_dsi_driver_data },
	{ .compatible = "mediatek,mt8183-dsi", .data = &mt8183_dsi_driver_data },
	{ .compatible = "mediatek,mt8186-dsi", .data = &mt8186_dsi_driver_data },
	{ .compatible = "mediatek,mt8188-dsi", .data = &mt8188_dsi_driver_data },
	{ .compatible = "mediatek,mt6878-dsi", .data = &mt6878_dsi_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dsi_of_match);

struct platform_driver mtk_dsi_driver = {
	.probe = mtk_dsi_probe,
	.remove = mtk_dsi_remove,
	.driver = {
		.name = "mtk-dsi",
		.of_match_table = mtk_dsi_of_match,
	},
};
