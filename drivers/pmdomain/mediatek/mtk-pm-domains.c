// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020 Collabora Ltd.
 */
#include <dt-bindings/clock/mediatek,mt6878-display-voter.h>
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_clk.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/mediatek/infracfg.h>
#include <linux/soc/mediatek/mt6878-display-gates.h>
#include <linux/soc/mediatek/mt6878-disp-iommu.h>
#include <linux/soc/mediatek/mt6878-display-voter.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include "mt6735-pm-domains.h"
#include "mt6795-pm-domains.h"
#include "mt6858-pm-domains.h"
#include "mt6877-pm-domains.h"
#include "mt6878-pm-domains.h"
#include "mt6878-display-pm-domains.h"
#include "mt6878-camera-pm-domains.h"
#include "mt6893-pm-domains.h"
#include "mt6897-pm-domains.h"
#include "mt8167-pm-domains.h"
#include "mt8173-pm-domains.h"
#include "mt8183-pm-domains.h"
#include "mt8186-pm-domains.h"
#include "mt8188-pm-domains.h"
#include "mt8189-pm-domains.h"
#include "mt8192-pm-domains.h"
#include "mt8195-pm-domains.h"
#include "mt8196-pm-domains.h"
#include "mt8365-pm-domains.h"

#define MTK_POLL_DELAY_US		10
#define MTK_POLL_TIMEOUT		USEC_PER_SEC

#define MTK_HWV_POLL_DELAY_US		5
#define MTK_HWV_POLL_TIMEOUT		(300 * USEC_PER_MSEC)

#define MTK_HWV_PREPARE_DELAY_US	1
#define MTK_HWV_PREPARE_TIMEOUT		(3 * USEC_PER_MSEC)

#define PWR_RST_B_BIT			BIT(0)
#define PWR_ISO_BIT			BIT(1)
#define PWR_ON_BIT			BIT(2)
#define PWR_ON_2ND_BIT			BIT(3)
#define PWR_CLK_DIS_BIT			BIT(4)
#define PWR_SRAM_CLKISO_BIT		BIT(5)
#define PWR_SRAM_ISOINT_B_BIT		BIT(6)

#define PWR_RTFF_SAVE			BIT(24)
#define PWR_RTFF_NRESTORE		BIT(25)
#define PWR_RTFF_CLK_DIS		BIT(26)
#define PWR_RTFF_SAVE_FLAG		BIT(27)
#define PWR_RTFF_UFS_CLK_DIS		BIT(28)

#define MTK_SIP_KERNEL_HWCCF_CONTROL	MTK_SIP_SMC_CMD(0x540)

/* Secure MTCMOS commands for modem subsystem */
#define MTK_MD_MTCMOS_ENABLE		18
#define MTK_MD_MTCMOS_DISABLE		19

struct scpsys_domain {
	struct generic_pm_domain genpd;
	const struct scpsys_domain_data *data;
	const struct scpsys_hwv_domain_data *hwv_data;
	struct scpsys *scpsys;
	int num_clks;
	struct clk_bulk_data *clks;
	int num_subsys_clks;
	struct clk_bulk_data *subsys_clks;
	struct regulator *supply;
	/* Mixed HWV state is serialized by genpd; faulted votes retain resources. */
	struct regmap *hwv_base;
	bool hwv_supply_held;
	bool hwv_clks_held;
	bool hwv_lp_held;
	bool hwv_on;
	bool hwv_faulted;
	/* Stage 93: genpd's own system-sleep prepare, saved before the guards. */
	int (*genpd_sleep_prepare)(struct device *dev);
	bool display_on;
	bool display_supply_held;
	bool display_clks_held;
	bool display_subsys_held;
	bool boot_retained;
};

struct scpsys {
	/* Monotonic fault latch: a failed child startup must also pin its parent. */
	bool display_faulted;
	bool retain_boot;
	bool boot_on_adoption;
	bool boot_acquisition_started;
	struct device *dev;
	struct regmap *base;
	const struct scpsys_soc_data *soc_data;
	u8 bus_prot_index[BUS_PROT_BLOCK_COUNT];
	struct regmap **bus_prot;
	struct genpd_onecell_data pd_data;
	struct generic_pm_domain *domains[];
};

static bool mt6878_boot_power_failed;

/*
 * Stage 82: the adopted DISP domain gets its real OFF/ON callbacks, but OFF
 * is refused until this is set at runtime, so boot matches merged81.
 */
static bool disp_power_cycle = true;	/* Stage 86b: default on */
module_param(disp_power_cycle, bool, 0644);
MODULE_PARM_DESC(disp_power_cycle, "Allow the adopted MT6878 DISP domain to power off");

/*
 * Stage 93: let system suspend (s2idle) pass the adopted DISP domain. Only
 * genpd's prepare/complete run; the noirq phase calls the drivers' own noirq
 * callbacks and never powers DISP off or on, so DISP power stays under the
 * validated runtime cycle (Stage 86b). Off by default = Stage 91 behaviour.
 */
static bool disp_system_sleep;
module_param(disp_system_sleep, bool, 0644);
MODULE_PARM_DESC(disp_system_sleep, "Stage 93: allow system suspend past the MT6878 DISP domain (noirq leaves DISP power alone)");

#define to_scpsys_domain(gpd) container_of(gpd, struct scpsys_domain, genpd)

static bool scpsys_domain_is_on(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	u32 mask = pd->data->sta_mask;
	u32 status, status2, mask2;

	mask2 = pd->data->sta2nd_mask ? pd->data->sta2nd_mask : mask;

	regmap_read(scpsys->base, pd->data->pwr_sta_offs, &status);
	status &= mask;

	regmap_read(scpsys->base, pd->data->pwr_sta2nd_offs, &status2);
	status2 &= mask2;

	/* A domain is on when both status bits are set. */
	return status && status2;
}

static bool scpsys_hwv_domain_is_disable_done(struct scpsys_domain *pd)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	u32 regs[2] = { hwv->done, hwv->clr_sta };
	u32 val[2];
	u32 mask = BIT(hwv->setclr_bit);

	regmap_multi_reg_read(pd->scpsys->base, regs, val, 2);

	/* Disable is done when the bit is set in DONE, cleared in CLR_STA */
	return (val[0] & mask) && !(val[1] & mask);
}

static bool scpsys_hwv_domain_is_enable_done(struct scpsys_domain *pd)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	u32 regs[3] = { hwv->done, hwv->en, hwv->set_sta };
	u32 val[3];
	u32 mask = BIT(hwv->setclr_bit);

	regmap_multi_reg_read(pd->scpsys->base, regs, val, 3);

	/* Enable is done when the bit is set in DONE and EN, cleared in SET_STA */
	return (val[0] & mask) && (val[1] & mask) && !(val[2] & mask);
}

static int scpsys_regulator_enable(struct regulator *supply);
static int scpsys_regulator_disable(struct regulator *supply);

static enum scpsys_mtcmos_type
scpsys_domain_type(const struct scpsys_soc_data *soc, u32 id)
{
	bool direct, voted;

	if (soc->type != SCPSYS_MTCMOS_TYPE_MIXED)
		return soc->type;
	direct = id < soc->num_domains && soc->domains_data[id].sta_mask;
	voted = id < soc->num_hwv_domains && soc->hwv_domains_data[id].name;
	if (direct == voted)
		return SCPSYS_MTCMOS_TYPE_MAX;
	return direct ? SCPSYS_MTCMOS_TYPE_DIRECT_CTL : SCPSYS_MTCMOS_TYPE_HW_VOTER;
}

static bool scpsys_domain_parent_valid(const struct scpsys_soc_data *soc,
				       u32 id, u32 parent)
{
	u32 expected = U32_MAX;
	unsigned int i;

	for (i = 0; i < soc->num_parents; i++)
		if (soc->parents[i].child == id)
			expected = soc->parents[i].parent;
	return parent == expected;
}

static bool scpsys_domain_hierarchy_complete(struct scpsys *scpsys)
{
	const struct scpsys_soc_data *soc = scpsys->soc_data;
	unsigned int i;

	for (i = 0; i < soc->num_parents; i++) {
		u32 parent = soc->parents[i].parent, child = soc->parents[i].child;

		if (parent >= scpsys->pd_data.num_domains ||
		    child >= scpsys->pd_data.num_domains ||
		    !scpsys->domains[parent] || !scpsys->domains[child])
			return false;
	}
	return true;
}

/* Propagate regmap errors instead of treating an unreadable bank as idle/off. */
static int scpsys_mixed_hwv_status(struct scpsys_domain *pd, bool on)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	u32 regs[3] = { hwv->done, on ? hwv->en : hwv->clr_sta, hwv->set_sta };
	u32 values[3], mask = BIT(hwv->setclr_bit);
	int ret;

	ret = regmap_multi_reg_read(pd->hwv_base, regs, values, on ? 3 : 2);
	if (ret)
		return ret;
	return (values[0] & mask) &&
		(on ? (values[1] & mask) && !(values[2] & mask) : !(values[1] & mask));
}

static int scpsys_require_off(struct scpsys_domain *pd)
{
	u32 values[5], mask;
	int ret;

	if (pd->hwv_data) {
		const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
		u32 regs[5] = { hwv->done, hwv->set, hwv->en, hwv->set_sta, hwv->clr_sta };

		ret = regmap_multi_reg_read(pd->hwv_base, regs, values, ARRAY_SIZE(regs));
		if (ret)
			return ret;
		mask = BIT(hwv->setclr_bit);
		if (!(values[0] & mask) ||
		    ((values[1] | values[2] | values[3] | values[4]) & mask))
			return -EBUSY;
		return 0;
	}

	ret = regmap_read(pd->scpsys->base, pd->data->ctl_offs, &values[0]);
	if (ret)
		return ret;
	ret = regmap_read(pd->scpsys->base, pd->data->pwr_sta_offs, &values[1]);
	if (ret)
		return ret;
	ret = regmap_read(pd->scpsys->base, pd->data->pwr_sta2nd_offs, &values[2]);
	if (ret)
		return ret;
	mask = pd->data->sta2nd_mask ?: pd->data->sta_mask;
	if ((values[0] & (PWR_ON_BIT | PWR_ON_2ND_BIT)) ||
	    (values[1] & pd->data->sta_mask) || (values[2] & mask))
		return -EBUSY;
	return 0;
}

static int scpsys_mixed_hwv_vote(struct scpsys_domain *pd, bool on, bool *issued)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	u32 mask = BIT(hwv->setclr_bit), value, offset = on ? hwv->set : hwv->clr;
	int ret, status;

	*issued = false;
	ret = regmap_read_poll_timeout(pd->hwv_base, hwv->done, value, value & mask,
				       MTK_HWV_POLL_DELAY_US, MTK_HWV_POLL_TIMEOUT);
	if (ret)
		return ret;
	/* A transport error cannot prove that the write did not reach hardware. */
	*issued = true;
	ret = regmap_write(pd->hwv_base, offset, mask);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(pd->hwv_base, offset, value,
				       on ? value & mask : !(value & mask),
				       MTK_HWV_PREPARE_DELAY_US, MTK_HWV_PREPARE_TIMEOUT);
	if (ret)
		return ret;
	if (!on)
		usleep_range(100, 110);
	ret = read_poll_timeout(scpsys_mixed_hwv_status, status, status != 0,
				MTK_HWV_POLL_DELAY_US, MTK_HWV_POLL_TIMEOUT, false, pd, on);
	return ret ?: (status < 0 ? status : 0);
}

static void scpsys_mixed_hwv_drop_lp(struct scpsys_domain *pd)
{
	if (pd->hwv_lp_held) {
		clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);
		pd->hwv_lp_held = false;
	}
}

static void scpsys_mixed_hwv_drop_resources(struct scpsys_domain *pd)
{
	scpsys_mixed_hwv_drop_lp(pd);
	if (pd->hwv_clks_held) {
		clk_bulk_disable_unprepare(pd->num_clks, pd->clks);
		pd->hwv_clks_held = false;
	}
	if (pd->hwv_supply_held) {
		scpsys_regulator_disable(pd->supply);
		pd->hwv_supply_held = false;
	}
}

static int scpsys_mixed_hwv_power_on(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain, genpd);
	bool issued, rollback_issued;
	int ret, rollback;

	if (READ_ONCE(pd->scpsys->display_faulted))
		return -EIO;
	if (pd->hwv_faulted)
		return -EIO;
	if (pd->hwv_on)
		return 0;
	ret = scpsys_regulator_enable(pd->supply);
	if (ret)
		return ret;
	pd->hwv_supply_held = true;
	ret = clk_bulk_prepare_enable(pd->num_clks, pd->clks);
	if (ret)
		goto drop_resources;
	pd->hwv_clks_held = true;
	ret = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);
	if (ret)
		goto drop_resources;
	pd->hwv_lp_held = true;
	ret = scpsys_mixed_hwv_vote(pd, true, &issued);
	if (ret) {
		if (issued) {
			rollback = scpsys_mixed_hwv_vote(pd, false, &rollback_issued);
			if (rollback) {
				pd->hwv_faulted = true;
				dev_err(pd->scpsys->dev, "HWV rollback failed; retaining resources\n");
				return ret;
			}
		}
		goto drop_resources;
	}
	pd->hwv_on = true;
	scpsys_mixed_hwv_drop_lp(pd);
	return 0;

drop_resources:
	scpsys_mixed_hwv_drop_resources(pd);
	return ret;
}

static int scpsys_mixed_hwv_power_off(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain, genpd);
	bool issued, rollback_issued;
	int ret, rollback;

	if (READ_ONCE(pd->scpsys->display_faulted))
		return -EIO;
	if (!pd->hwv_supply_held && !pd->hwv_clks_held)
		return 0;
	if (!pd->hwv_lp_held) {
		ret = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);
		if (ret)
			return ret;
		pd->hwv_lp_held = true;
	}
	ret = scpsys_mixed_hwv_vote(pd, false, &issued);
	if (ret) {
		if (!issued) {
			if (!pd->hwv_faulted)
				scpsys_mixed_hwv_drop_lp(pd);
			return ret;
		}
		rollback = scpsys_mixed_hwv_vote(pd, true, &rollback_issued);
		if (rollback) {
			pd->hwv_faulted = true;
			pd->hwv_on = false;
			dev_err(pd->scpsys->dev, "HWV restore failed; retaining resources\n");
			return ret;
		}
		pd->hwv_faulted = false;
		pd->hwv_on = true;
		scpsys_mixed_hwv_drop_lp(pd);
		return ret;
	}
	pd->hwv_on = false;
	pd->hwv_faulted = false;
	scpsys_mixed_hwv_drop_resources(pd);
	return 0;
}

static int scpsys_sec_infra_power_on(bool on)
{
	struct arm_smccc_res res;
	unsigned long cmd = on ? 1 : 0;

	arm_smccc_smc(MTK_SIP_KERNEL_HWCCF_CONTROL, cmd, 0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

static int scpsys_sram_enable(struct scpsys_domain *pd)
{
	u32 expected_ack, pdn_ack = pd->data->sram_pdn_ack_bits;
	struct scpsys *scpsys = pd->scpsys;
	unsigned int tmp;
	int ret;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_SRAM_PDN_INVERTED)) {
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, pd->data->sram_pdn_bits);
		expected_ack = pdn_ack;
	} else {
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, pd->data->sram_pdn_bits);
		expected_ack = 0;
	}

	/* Either wait until SRAM_PDN_ACK all 1 or 0 */
	ret = regmap_read_poll_timeout(scpsys->base, pd->data->ctl_offs, tmp,
				       (tmp & pdn_ack) == expected_ack,
				       MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
	if (ret < 0)
		return ret;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_SRAM_ISO)) {
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_SRAM_ISOINT_B_BIT);
		udelay(1);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_SRAM_CLKISO_BIT);
	}

	return 0;
}

static int scpsys_sram_disable(struct scpsys_domain *pd)
{
	u32 expected_ack, pdn_ack = pd->data->sram_pdn_ack_bits;
	struct scpsys *scpsys = pd->scpsys;
	unsigned int tmp;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_SRAM_ISO)) {
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_SRAM_CLKISO_BIT);
		udelay(1);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_SRAM_ISOINT_B_BIT);
	}

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_SRAM_PDN_INVERTED)) {
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, pd->data->sram_pdn_bits);
		expected_ack = 0;
	} else {
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, pd->data->sram_pdn_bits);
		expected_ack = pdn_ack;
	}

	/* Either wait until SRAM_PDN_ACK all 1 or 0 */
	return regmap_read_poll_timeout(scpsys->base, pd->data->ctl_offs, tmp,
					(tmp & pdn_ack) == expected_ack,
					MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
}

static struct regmap *scpsys_bus_protect_get_regmap(struct scpsys_domain *pd,
						    const struct scpsys_bus_prot_data *bpd)
{
	struct scpsys *scpsys = pd->scpsys;
	unsigned short block_idx = scpsys->bus_prot_index[bpd->bus_prot_block];

	return scpsys->bus_prot[block_idx];
}

static struct regmap *scpsys_bus_protect_get_sta_regmap(struct scpsys_domain *pd,
							const struct scpsys_bus_prot_data *bpd)
{
	struct scpsys *scpsys = pd->scpsys;
	int block_idx = scpsys->bus_prot_index[bpd->bus_prot_sta_block];

	return scpsys->bus_prot[block_idx];
}

static int scpsys_bus_protect_clear(struct scpsys_domain *pd,
				    const struct scpsys_bus_prot_data *bpd)
{
	struct regmap *sta_regmap = scpsys_bus_protect_get_sta_regmap(pd, bpd);
	struct regmap *regmap = scpsys_bus_protect_get_regmap(pd, bpd);
	u32 sta_mask = bpd->bus_prot_sta_mask;
	u32 expected_ack;
	u32 val;

	expected_ack = (bpd->bus_prot_sta_block == BUS_PROT_BLOCK_INFRA_NAO ? sta_mask : 0);

	if (bpd->flags & BUS_PROT_REG_UPDATE)
		regmap_clear_bits(regmap, bpd->bus_prot_clr, bpd->bus_prot_set_clr_mask);
	else
		regmap_write(regmap, bpd->bus_prot_clr, bpd->bus_prot_set_clr_mask);

	if (bpd->flags & BUS_PROT_IGNORE_CLR_ACK)
		return 0;

	return regmap_read_poll_timeout(sta_regmap, bpd->bus_prot_sta,
					val, (val & sta_mask) == expected_ack,
					MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
}

static int scpsys_bus_protect_set(struct scpsys_domain *pd,
				  const struct scpsys_bus_prot_data *bpd)
{
	struct regmap *sta_regmap = scpsys_bus_protect_get_sta_regmap(pd, bpd);
	struct regmap *regmap = scpsys_bus_protect_get_regmap(pd, bpd);
	u32 sta_mask = bpd->bus_prot_sta_mask;
	u32 val;

	if (bpd->flags & BUS_PROT_REG_UPDATE)
		regmap_set_bits(regmap, bpd->bus_prot_set, bpd->bus_prot_set_clr_mask);
	else
		regmap_write(regmap, bpd->bus_prot_set, bpd->bus_prot_set_clr_mask);

	return regmap_read_poll_timeout(sta_regmap, bpd->bus_prot_sta,
					val, (val & sta_mask) == sta_mask,
					MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
}

static int scpsys_bus_protect_enable(struct scpsys_domain *pd, u8 flags)
{
	for (int i = 0; i < SPM_MAX_BUS_PROT_DATA; i++) {
		const struct scpsys_bus_prot_data *bpd = &pd->data->bp_cfg[i];
		int ret;

		if (!bpd->bus_prot_set_clr_mask)
			break;

		if ((bpd->flags & BUS_PROT_IGNORE_SUBCLK) !=
		    (flags & BUS_PROT_IGNORE_SUBCLK))
			continue;

		if (bpd->flags & BUS_PROT_INVERTED)
			ret = scpsys_bus_protect_clear(pd, bpd);
		else
			ret = scpsys_bus_protect_set(pd, bpd);
		if (ret)
			return ret;
	}

	return 0;
}

static int scpsys_bus_protect_disable(struct scpsys_domain *pd, u8 flags)
{
	for (int i = SPM_MAX_BUS_PROT_DATA - 1; i >= 0; i--) {
		const struct scpsys_bus_prot_data *bpd = &pd->data->bp_cfg[i];
		int ret;

		if (!bpd->bus_prot_set_clr_mask)
			continue;

		if ((bpd->flags & BUS_PROT_IGNORE_SUBCLK) !=
		    (flags & BUS_PROT_IGNORE_SUBCLK))
			continue;

		if (bpd->flags & BUS_PROT_INVERTED)
			ret = scpsys_bus_protect_set(pd, bpd);
		else
			ret = scpsys_bus_protect_clear(pd, bpd);
		if (ret)
			return ret;
	}

	return 0;
}

static int scpsys_regulator_enable(struct regulator *supply)
{
	return supply ? regulator_enable(supply) : 0;
}

static int scpsys_regulator_disable(struct regulator *supply)
{
	return supply ? regulator_disable(supply) : 0;
}

static int scpsys_hwv_power_on(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain, genpd);
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	struct scpsys *scpsys = pd->scpsys;
	u32 val;
	int ret;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_INFRA_PWR_CTL)) {
		ret = scpsys_sec_infra_power_on(true);
		if (ret)
			return ret;
	}

	ret = scpsys_regulator_enable(pd->supply);
	if (ret)
		goto err_infra;

	ret = clk_bulk_prepare_enable(pd->num_clks, pd->clks);
	if (ret)
		goto err_reg;

	/* For HWV the subsys clocks refer to the HWV low power subsystem */
	ret = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);
	if (ret)
		goto err_disable_clks;

	/* Make sure the HW Voter is idle and able to accept commands */
	ret = regmap_read_poll_timeout_atomic(scpsys->base, hwv->done, val,
					      val & BIT(hwv->setclr_bit),
					      MTK_HWV_POLL_DELAY_US,
					      MTK_HWV_POLL_TIMEOUT);
	if (ret) {
		dev_err(scpsys->dev, "Failed to power on: HW Voter busy.\n");
		goto err_disable_subsys_clks;
	}

	/*
	 * Instruct the HWV to power on the MTCMOS (power domain): after that,
	 * the same bit will be unset immediately by the hardware.
	 */
	regmap_write(scpsys->base, hwv->set, BIT(hwv->setclr_bit));

	/*
	 * Wait until the HWV sets the bit again, signalling that its internal
	 * state machine was started and it now processing the vote command.
	 */
	ret = regmap_read_poll_timeout_atomic(scpsys->base, hwv->set, val,
					      val & BIT(hwv->setclr_bit),
					      MTK_HWV_PREPARE_DELAY_US,
					      MTK_HWV_PREPARE_TIMEOUT);
	if (ret) {
		dev_err(scpsys->dev, "Failed to power on: HW Voter not starting.\n");
		goto err_disable_subsys_clks;
	}

	/* Wait for ACK, signalling that the MTCMOS was enabled */
	ret = readx_poll_timeout_atomic(scpsys_hwv_domain_is_enable_done, pd, val, val,
					MTK_HWV_POLL_DELAY_US, MTK_HWV_POLL_TIMEOUT);
	if (ret) {
		dev_err(scpsys->dev, "Failed to power on: HW Voter ACK timeout.\n");
		goto err_disable_subsys_clks;
	}

	/* It's done! Disable the HWV low power subsystem clocks */
	clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_INFRA_PWR_CTL))
		scpsys_sec_infra_power_on(false);

	return 0;

err_disable_subsys_clks:
	clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);
err_disable_clks:
	clk_bulk_disable_unprepare(pd->num_clks, pd->clks);
err_reg:
	scpsys_regulator_disable(pd->supply);
err_infra:
	if (MTK_SCPD_CAPS(pd, MTK_SCPD_INFRA_PWR_CTL))
		scpsys_sec_infra_power_on(false);
	return ret;
};

static int scpsys_hwv_power_off_internal(struct scpsys_domain *pd)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	struct scpsys *scpsys = pd->scpsys;
	u32 val;
	int ret;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_INFRA_PWR_CTL)) {
		ret = scpsys_sec_infra_power_on(true);
		if (ret)
			return ret;
	}

	ret = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);
	if (ret)
		goto err_infra;

	/* Make sure the HW Voter is idle and able to accept commands */
	ret = regmap_read_poll_timeout_atomic(scpsys->base, hwv->done, val,
					      val & BIT(hwv->setclr_bit),
					      MTK_HWV_POLL_DELAY_US,
					      MTK_HWV_POLL_TIMEOUT);
	if (ret)
		goto err_disable_subsys_clks;


	/*
	 * Instruct the HWV to power off the MTCMOS (power domain): differently
	 * from poweron, the bit will be kept set.
	 */
	regmap_write(scpsys->base, hwv->clr, BIT(hwv->setclr_bit));

	/*
	 * Wait until the HWV clears the bit, signalling that its internal
	 * state machine was started and it now processing the clear command.
	 */
	ret = regmap_read_poll_timeout_atomic(scpsys->base, hwv->clr, val,
					      !(val & BIT(hwv->setclr_bit)),
					      MTK_HWV_PREPARE_DELAY_US,
					      MTK_HWV_PREPARE_TIMEOUT);
	if (ret)
		goto err_disable_subsys_clks;

	/* Poweroff needs 100us for the HW to stabilize */
	udelay(100);

	/* Wait for ACK, signalling that the MTCMOS was disabled */
	ret = readx_poll_timeout_atomic(scpsys_hwv_domain_is_disable_done, pd, val, val,
					MTK_HWV_POLL_DELAY_US, MTK_HWV_POLL_TIMEOUT);
	if (ret)
		goto err_disable_subsys_clks;

	clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);
	clk_bulk_disable_unprepare(pd->num_clks, pd->clks);

	scpsys_regulator_disable(pd->supply);

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_INFRA_PWR_CTL))
		scpsys_sec_infra_power_on(false);

	return 0;

err_disable_subsys_clks:
	clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);
err_infra:
	if (MTK_SCPD_CAPS(pd, MTK_SCPD_INFRA_PWR_CTL))
		scpsys_sec_infra_power_on(false);
	return ret;
};

static int scpsys_hwv_power_off(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain, genpd);

	return scpsys_hwv_power_off_internal(pd);
}

static int scpsys_ctl_pwrseq_on(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	bool do_rtff_nrestore, tmp;
	int ret;

	/* subsys power on */
	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_ON_BIT);
	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_ON_2ND_BIT);

	/* wait until PWR_ACK = 1 */
	ret = readx_poll_timeout(scpsys_domain_is_on, pd, tmp, tmp, MTK_POLL_DELAY_US,
				 MTK_POLL_TIMEOUT);
	if (ret < 0)
		return ret;

	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_CLK_DIS_BIT);
	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_ISO_BIT);
	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);

	/*
	 * RTFF HW state may be modified by secure world or remote processors.
	 *
	 * With the only exception of STOR_UFS, which always needs save/restore,
	 * check if this power domain's RTFF is already on before trying to do
	 * the NRESTORE procedure, otherwise the system will lock up.
	 */
	switch (pd->data->rtff_type) {
	case SCPSYS_RTFF_TYPE_GENERIC:
	case SCPSYS_RTFF_TYPE_PCIE_PHY:
	{
		u32 ctl_status;

		regmap_read(scpsys->base, pd->data->ctl_offs, &ctl_status);
		do_rtff_nrestore = ctl_status & PWR_RTFF_SAVE_FLAG;
		break;
	}
	case SCPSYS_RTFF_TYPE_STOR_UFS:
		/* STOR_UFS always needs NRESTORE */
		do_rtff_nrestore = true;
		break;
	default:
		do_rtff_nrestore = false;
		break;
	}

	/* Return early if RTFF NRESTORE shall not be done */
	if (!do_rtff_nrestore)
		return 0;

	switch (pd->data->rtff_type) {
	case SCPSYS_RTFF_TYPE_GENERIC:
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE_FLAG);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_CLK_DIS);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_NRESTORE);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_NRESTORE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_CLK_DIS);
		break;
	case SCPSYS_RTFF_TYPE_PCIE_PHY:
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE_FLAG);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_NRESTORE);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_NRESTORE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_CLK_DIS);
		break;
	case SCPSYS_RTFF_TYPE_STOR_UFS:
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_UFS_CLK_DIS);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_NRESTORE);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_NRESTORE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_UFS_CLK_DIS);
		break;
	default:
		break;
	}

	return 0;
}

static int scpsys_ctl_pwrseq_off(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	bool tmp;
	int ret;

	switch (pd->data->rtff_type) {
	case SCPSYS_RTFF_TYPE_GENERIC:
	case SCPSYS_RTFF_TYPE_PCIE_PHY:
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_CLK_DIS);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_CLK_DIS);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE_FLAG);
		break;
	case SCPSYS_RTFF_TYPE_STOR_UFS:
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_UFS_CLK_DIS);
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_SAVE);
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RTFF_UFS_CLK_DIS);
		break;
	default:
		break;
	}

	/* subsys power off */
	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_ISO_BIT);

	/* Wait for RTFF HW to sync buck isolation state if this is PCIe PHY RTFF */
	if (pd->data->rtff_type == SCPSYS_RTFF_TYPE_PCIE_PHY)
		udelay(1);

	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_CLK_DIS_BIT);
	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);
	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_ON_2ND_BIT);
	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_ON_BIT);

	/* wait until PWR_ACK = 0 */
	ret = readx_poll_timeout(scpsys_domain_is_on, pd, tmp, !tmp, MTK_POLL_DELAY_US,
				 MTK_POLL_TIMEOUT);
	if (ret < 0)
		return ret;

	return 0;
}

static int scpsys_simple_pwrseq_on(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;

	/* Enable subsys clock input and trigger power domain reset state */
	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_CLK_DIS_BIT);
	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);

	/* Wait for the hardware to stabilize */
	udelay(1);

	/* Get out of reset: set power on */
	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);

	return 0;
}

static int scpsys_simple_pwrseq_off(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;

	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);
	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_CLK_DIS_BIT);

	return 0;
}

static int scpsys_modem_pwrseq_on(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	bool tmp;
	int ret;

	if (!MTK_SCPD_CAPS(pd, MTK_SCPD_SKIP_RESET_B))
		regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);

	regmap_set_bits(scpsys->base, pd->data->ctl_offs, PWR_ON_BIT);

	/* wait until PWR_ACK = 1 */
	ret = readx_poll_timeout(scpsys_domain_is_on, pd, tmp, tmp, MTK_POLL_DELAY_US,
				 MTK_POLL_TIMEOUT);
	if (ret < 0)
		return ret;

	return 0;
}

static int scpsys_modem_pwrseq_off(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	bool tmp;
	int ret;

	regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_ON_BIT);

	if (!MTK_SCPD_CAPS(pd, MTK_SCPD_SKIP_RESET_B))
		regmap_clear_bits(scpsys->base, pd->data->ctl_offs, PWR_RST_B_BIT);

	/* wait until PWR_ACK = 0 */
	ret = readx_poll_timeout(scpsys_domain_is_on, pd, tmp, !tmp, MTK_POLL_DELAY_US,
				 MTK_POLL_TIMEOUT);
	if (ret < 0)
		return ret;

	return 0;
}

static bool scpsys_modem_sec_poll(unsigned long cmd)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, cmd, 1, 0, 0, 0, 0, 0, &res);

	return res.a0 == 0;
}

static int scpsys_modem_sec_power_on(bool on)
{
	struct arm_smccc_res res;
	unsigned long cmd = on ? MTK_MD_MTCMOS_ENABLE : MTK_MD_MTCMOS_DISABLE;
	bool tmp;
	int ret;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, cmd, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0 == 0)
		return 0;

	ret = readx_poll_timeout(scpsys_modem_sec_poll, cmd, tmp, tmp,
				 MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
	if (ret < 0)
		return ret;

	return 0;
}

/* MT6878 native DISP only: failures retain resources until reboot. */
static int scpsys_display_fault(struct scpsys_domain *pd, int ret)
{
	WRITE_ONCE(pd->scpsys->display_faulted, true);
	dev_err(pd->scpsys->dev, "native DISP failed (%d); hierarchy retained until reboot\n", ret);
	return ret;
}

static int scpsys_display_gates(struct scpsys_domain *pd, bool idle)
{
	int i, ret;

	if (pd->num_subsys_clks != 2)
		return -EINVAL;
	for (i = 0; i < pd->num_subsys_clks; i++) {
		ret = mt6878_display_gates_check(pd->subsys_clks[i].clk, i, idle);
		if (ret)
			return ret;
	}
	return 0;
}

static int scpsys_boot_hwv_state(struct scpsys_domain *pd, bool *voted)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	u32 regs[] = { hwv->done, hwv->set, hwv->en, hwv->set_sta, hwv->clr_sta };
	u32 values[ARRAY_SIZE(regs)], mask = BIT(hwv->setclr_bit);
	int ret;

	ret = regmap_multi_reg_read(pd->hwv_base, regs, values, ARRAY_SIZE(regs));
	if (ret)
		return ret;
	if (!(values[0] & mask) || ((values[1] ^ values[2]) & mask) ||
	    ((values[3] | values[4]) & mask))
		return -EHOSTDOWN;

	*voted = values[2] & mask;
	return 0;
}

static int scpsys_boot_check(struct scpsys_domain *pd, bool allow_unvoted)
{
	const struct scpsys_bus_prot_data *bpd;
	u32 value, required, blocked, sta_mask;
	bool voted;
	int ret;

	if (pd->hwv_data) {
		ret = scpsys_boot_hwv_state(pd, &voted);
		if (ret)
			return ret;
		return voted || allow_unvoted ? 0 : -EHOSTDOWN;
	}

	required = PWR_RST_B_BIT | PWR_ON_BIT | PWR_ON_2ND_BIT |
		   pd->data->sta_mask | pd->data->sta2nd_mask;
	blocked = PWR_ISO_BIT | PWR_CLK_DIS_BIT | pd->data->sram_pdn_bits |
		  pd->data->sram_pdn_ack_bits;
	ret = regmap_read(pd->scpsys->base, pd->data->ctl_offs, &value);
	if (ret)
		return ret;
	if ((value & (required | blocked)) != required)
		return -EHOSTDOWN;

	bpd = &pd->data->bp_cfg[0];
	sta_mask = bpd->bus_prot_sta_mask;
	if (pd->scpsys->boot_on_adoption) {
		/* MT6878 DISP protection request lives in INFRACFG. */
		ret = regmap_read(scpsys_bus_protect_get_regmap(pd, bpd), 0x0c10, &value);
		if (ret)
			return ret;
		if (value & bpd->bus_prot_set_clr_mask)
			return -EBUSY;

		/* Trial exception for the observed retained-LK status only. */
		sta_mask &= ~BIT(18);
	}
	ret = regmap_read(scpsys_bus_protect_get_sta_regmap(pd, bpd),
			  bpd->bus_prot_sta, &value);
	if (ret)
		return ret;
	return value & sta_mask ? -EBUSY : 0;
}

static int scpsys_boot_is_on(struct scpsys_domain *pd)
{
	return scpsys_boot_check(pd, false);
}

/* Called only after the retained clocks and failure latch are armed. */
static int scpsys_adopt_boot_hwv(struct scpsys_domain *pd)
{
	const struct scpsys_hwv_domain_data *hwv = pd->hwv_data;
	u32 value, mask = BIT(hwv->setclr_bit);
	bool voted;
	int ret, status;

	ret = scpsys_boot_hwv_state(pd, &voted);
	if (ret || voted)
		return ret;

	ret = regmap_write(pd->hwv_base, hwv->set, mask);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(pd->hwv_base, hwv->set, value, value & mask,
				       MTK_HWV_PREPARE_DELAY_US, MTK_HWV_PREPARE_TIMEOUT);
	if (ret)
		return ret;

	ret = read_poll_timeout(scpsys_mixed_hwv_status, status, status != 0,
				MTK_HWV_POLL_DELAY_US, MTK_HWV_POLL_TIMEOUT,
				false, pd, true);
	return ret ?: (status < 0 ? status : 0);
}

static int scpsys_boot_power_on(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = to_scpsys_domain(genpd);

	if (READ_ONCE(pd->scpsys->display_faulted))
		return -EIO;
	return scpsys_boot_is_on(pd);
}

static int scpsys_boot_power_off(struct generic_pm_domain *genpd)
{
	return -EBUSY;
}

static bool scpsys_clock_is_boot_held(struct clk *clk)
{
	struct clk_hw *hw = __clk_get_hw(clk);

	return hw && (clk_hw_get_flags(hw) & CLK_IS_CRITICAL) &&
	       clk_hw_is_prepared(hw) && __clk_is_enabled(clk);
}

static int scpsys_display_power_on(struct generic_pm_domain *genpd);
static int scpsys_display_power_off(struct generic_pm_domain *genpd);

static int scpsys_retain_boot(struct scpsys_domain *pd)
{
	unsigned int vote = pd->hwv_data ? CLK_MT6878_MMINFRA_VOTE : CLK_MT6878_DISP_VOTE;
	unsigned int i;
	int ret;

	/* The native binding has no supply, avoiding regulator state changes. */
	if (pd->supply || pd->num_clks != 1)
		return -EINVAL;
	ret = mt6878_display_vote_check_boot(pd->clks[0].clk, vote);
	if (ret)
		return ret;
	ret = scpsys_boot_check(pd, pd->scpsys->boot_on_adoption);
	if (ret)
		return ret;
	if (!scpsys_clock_is_boot_held(pd->clks[0].clk))
		return -EHOSTDOWN;
	if (pd->data) {
		ret = scpsys_display_gates(pd, false);
		if (ret)
			return ret;
	}
	for (i = 0; i < pd->num_subsys_clks; i++) {
		/*
		 * LK never uses MDP, so MDP_SMI0 is gated at boot (Stage 61,
		 * MDP CG 0x1f000100 = 0xffffffff). Adoption ungates such a
		 * subsystem gate below instead of requiring a boot hold.
		 */
		if (!scpsys_clock_is_boot_held(pd->subsys_clks[i].clk) &&
		    !pd->scpsys->boot_on_adoption)
			return -EHOSTDOWN;
	}

	/* After this point a failed adoption retains handles until reboot. */
	pd->boot_retained = true;
	pd->scpsys->boot_acquisition_started = true;
	ret = clk_bulk_prepare_enable(pd->num_clks, pd->clks);
	if (ret)
		goto fault;
	if (pd->hwv_data)
		pd->hwv_clks_held = true;
	else
		pd->display_clks_held = true;

	ret = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);
	if (ret)
		goto fault;
	if (pd->scpsys->boot_on_adoption && pd->hwv_data) {
		ret = scpsys_adopt_boot_hwv(pd);
		if (ret)
			goto fault;
	}
	ret = scpsys_boot_is_on(pd);
	if (ret)
		goto fault;

	if (pd->hwv_data) {
		pd->hwv_supply_held = true;
		pd->hwv_on = true;
	} else {
		pd->display_supply_held = true;
		pd->display_subsys_held = true;
		pd->display_on = true;
	}
	if (pd->hwv_data || !pd->data) {
		pd->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
		pd->genpd.power_on = scpsys_boot_power_on;
		pd->genpd.power_off = scpsys_boot_power_off;
	} else {
		/* Stage 82: real DISP callbacks; OFF gated by disp_power_cycle. */
		pd->genpd.power_on = scpsys_display_power_on;
		pd->genpd.power_off = scpsys_display_power_off;
		/*
		 * Stage 84b: sync_state never runs for this provider (the DSC node
		 * is a DT consumer without a bound driver), so genpd's boot stay_on
		 * would pin DISP on forever. disp_power_cycle (default off) already
		 * refuses OFF until enabled at runtime.
		 */
		pd->genpd.flags |= GENPD_FLAG_NO_STAY_ON;
	}
	return 0;

fault:
	WRITE_ONCE(pd->scpsys->display_faulted, true);
	WRITE_ONCE(mt6878_boot_power_failed, true);
	return ret;
}

static int scpsys_display_poll(struct scpsys_domain *pd, u32 mask, u32 expected)
{
	u32 val;

	return regmap_read_poll_timeout(pd->scpsys->base, pd->data->ctl_offs,
					val, (val & mask) == expected,
					MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
}

static int scpsys_display_update(struct scpsys_domain *pd, u32 mask, u32 value)
{
	return regmap_update_bits(pd->scpsys->base, pd->data->ctl_offs, mask, value);
}

/* Only the fixed MT6878 DISP table uses these callbacks. */
static int scpsys_display_bus(struct scpsys_domain *pd, bool protect)
{
	const struct scpsys_bus_prot_data *bpd = &pd->data->bp_cfg[0];
	struct regmap *map = scpsys_bus_protect_get_regmap(pd, bpd);
	struct regmap *sta = scpsys_bus_protect_get_sta_regmap(pd, bpd);
	u32 val;
	int ret;

	ret = regmap_write(map, protect ? bpd->bus_prot_set : bpd->bus_prot_clr,
			   bpd->bus_prot_set_clr_mask);
	/* The vendor DISP table deliberately omits the clear ACK. */
	if (ret || !protect)
		return ret;
	return regmap_read_poll_timeout(sta, bpd->bus_prot_sta, val,
					(val & bpd->bus_prot_sta_mask) == bpd->bus_prot_sta_mask,
					MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
}

static int scpsys_display_sram(struct scpsys_domain *pd, bool on)
{
	u32 bits = pd->data->sram_pdn_bits;
	int ret;

	ret = scpsys_display_update(pd, bits, on ? 0 : bits);
	if (ret)
		return ret;
	bits = pd->data->sram_pdn_ack_bits;
	return scpsys_display_poll(pd, bits, on ? 0 : bits);
}

/*
 * Stage 85: LK leaves every display SMI larb port in IOMMU bypass, and the
 * native scanout pool relies on it. A DISP power cycle resets NON_SEC_CON
 * (0x380 + 4 * port) bit 0 (MMU_EN) to 1. Restore bypass after power-on.
 */
static void scpsys_display_larb_bypass(struct scpsys_domain *pd)
{
	static const struct { phys_addr_t base; unsigned int ports; } larbs[] = {
		{ 0x1401e000, 7 }, { 0x1401f000, 6 },
	};
	unsigned int i, p;

	for (i = 0; i < ARRAY_SIZE(larbs); i++) {
		void __iomem *base = ioremap(larbs[i].base, 0x400);

		if (!base)
			continue;
		for (p = 0; p < larbs[i].ports; p++)
			writel(0, base + 0x380 + 4 * p);
		iounmap(base);
	}
	dev_info(pd->scpsys->dev, "Stage 85: larb0/larb1 ports restored to bypass\n");
}

static int scpsys_display_power_on(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = to_scpsys_domain(genpd);
	u32 ack = pd->data->sta_mask | pd->data->sta2nd_mask;
	int ret;

	if (READ_ONCE(pd->scpsys->display_faulted))
		return -EIO;
	if (pd->display_on)
		return 0;
	ret = scpsys_display_gates(pd, true);
	if (ret)
		return scpsys_display_fault(pd, ret);
	ret = scpsys_regulator_enable(pd->supply);
	if (ret)
		return ret;
	pd->display_supply_held = true;
	ret = clk_bulk_prepare_enable(pd->num_clks, pd->clks);
	if (ret)
		goto fault;
	pd->display_clks_held = true;
	ret = scpsys_display_update(pd, PWR_ON_BIT, PWR_ON_BIT);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_ON_2ND_BIT, PWR_ON_2ND_BIT);
	if (ret)
		goto fault;
	ret = scpsys_display_poll(pd, ack, ack);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_CLK_DIS_BIT, 0);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_ISO_BIT, 0);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_RST_B_BIT, PWR_RST_B_BIT);
	if (ret)
		goto fault;
	ret = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);
	if (ret)
		goto fault;
	pd->display_subsys_held = true;
	ret = scpsys_display_sram(pd, true);
	if (ret)
		goto fault;
	ret = scpsys_display_bus(pd, false);
	if (ret)
		goto fault;
	pd->display_on = true;
	if (pd->boot_retained) {
		/* The vendor DISP CLR has no ACK wait; Android saw it clear in ~7 ms. */
		usleep_range(10000, 12000);
		scpsys_display_larb_bypass(pd);
		/* Stage 86: re-open MMSYS (firmware display-VA) and re-translate RDMA0. */
		mt6878_disp_iommu_reapply();
		dev_info(pd->scpsys->dev, "Stage 82: DISP powered on\n");
	}
	return 0;

fault:
	return scpsys_display_fault(pd, ret);
}

static int scpsys_display_power_off(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = to_scpsys_domain(genpd);
	u32 ack = pd->data->sta_mask | pd->data->sta2nd_mask;
	int ret;

	if (READ_ONCE(pd->scpsys->display_faulted))
		return -EIO;
	if (pd->boot_retained && pd->display_on) {
		int held;

		if (!READ_ONCE(disp_power_cycle))
			return -EBUSY;
		/*
		 * Stage 86b: after a power cycle the MMSYS crossbar stays locked
		 * until the display-VA re-run, which needs translated scanout.
		 * Never power off before the boot-time attach has passed.
		 */
		if (!mt6878_disp_iommu_attached())
			return -EBUSY;
		/* Refuse before any hardware access unless only our SMI gates remain. */
		held = mt6878_display_gates_held(pd->subsys_clks[0].clk, false);
		if (held != pd->num_subsys_clks) {
			dev_info(pd->scpsys->dev, "Stage 82: DISP off refused, %d gates held (need %u)\n",
				 held, pd->num_subsys_clks);
			mt6878_display_gates_held(pd->subsys_clks[0].clk, true);
			return -EBUSY;
		}
		dev_info(pd->scpsys->dev, "Stage 82: DISP power off\n");
	}
	ret = scpsys_display_gates(pd, !pd->display_on);
	if (ret)
		goto fault;
	if (!pd->display_on)
		return 0;
	ret = scpsys_display_bus(pd, true);
	if (ret)
		goto fault;
	ret = scpsys_display_sram(pd, false);
	if (ret)
		goto fault;
	clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);
	pd->display_subsys_held = false;
	/* Void unprepare cannot report a failed close: consult provider state. */
	ret = scpsys_display_gates(pd, true);
	if (ret)
		goto fault;
	if (pd->boot_retained) {
		ret = mt6878_display_gates_power_lost(pd->subsys_clks[0].clk);
		if (ret)
			goto fault;
	}
	ret = scpsys_display_update(pd, PWR_ISO_BIT, PWR_ISO_BIT);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_CLK_DIS_BIT, PWR_CLK_DIS_BIT);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_RST_B_BIT, 0);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_ON_2ND_BIT, 0);
	if (ret)
		goto fault;
	ret = scpsys_display_update(pd, PWR_ON_BIT, 0);
	if (ret)
		goto fault;
	/* Both ACKs must be clear; one missing ACK is not a powered-off domain. */
	ret = scpsys_display_poll(pd, ack, 0);
	if (ret)
		goto fault;
	clk_bulk_disable_unprepare(pd->num_clks, pd->clks);
	pd->display_clks_held = false;
	ret = scpsys_regulator_disable(pd->supply);
	if (ret)
		goto fault;
	pd->display_supply_held = false;
	pd->display_on = false;
	return 0;

fault:
	return scpsys_display_fault(pd, ret);
}

static int scpsys_power_on(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain, genpd);
	struct scpsys *scpsys = pd->scpsys;
	int ret;

	ret = scpsys_regulator_enable(pd->supply);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(pd->num_clks, pd->clks);
	if (ret)
		goto err_reg;

	if (pd->data->ext_buck_iso_offs && MTK_SCPD_CAPS(pd, MTK_SCPD_EXT_BUCK_ISO))
		regmap_clear_bits(scpsys->base, pd->data->ext_buck_iso_offs,
				  pd->data->ext_buck_iso_mask);

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_SECURE_PWRSEQ))
		ret = scpsys_modem_sec_power_on(true);
	else if (MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_PWRSEQ))
		ret = scpsys_modem_pwrseq_on(pd);
	else if (MTK_SCPD_CAPS(pd, MTK_SCPD_SIMPLE_PWRSEQ))
		ret = scpsys_simple_pwrseq_on(pd);
	else
		ret = scpsys_ctl_pwrseq_on(pd);

	if (ret)
		goto err_pwr_ack;

	/*
	 * In MT8189 mminfra power domain, the bus protect policy separates
	 * into two parts, one is set before subsys clocks enabled, and another
	 * need to enable after subsys clocks enable.
	 */
	ret = scpsys_bus_protect_disable(pd, BUS_PROT_IGNORE_SUBCLK);
	if (ret < 0)
		goto err_pwr_ack;

	/*
	 * In few Mediatek platforms(e.g. MT6779), the bus protect policy is
	 * stricter, which leads to bus protect release must be prior to bus
	 * access.
	 */
	if (!MTK_SCPD_CAPS(pd, MTK_SCPD_STRICT_BUS_PROTECTION)) {
		ret = clk_bulk_prepare_enable(pd->num_subsys_clks,
					      pd->subsys_clks);
		if (ret)
			goto err_pwr_ack;
	}

	if (!MTK_SCPD_CAPS(pd, MTK_SCPD_SIMPLE_PWRSEQ) &&
	    !MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_SECURE_PWRSEQ)) {
		ret = scpsys_sram_enable(pd);
		if (ret < 0)
			goto err_disable_subsys_clks;
	}

	ret = scpsys_bus_protect_disable(pd, 0);
	if (ret < 0)
		goto err_disable_sram;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_STRICT_BUS_PROTECTION)) {
		ret = clk_bulk_prepare_enable(pd->num_subsys_clks,
					      pd->subsys_clks);
		if (ret)
			goto err_enable_bus_protect;
	}

	return 0;

err_enable_bus_protect:
	scpsys_bus_protect_enable(pd, 0);
err_disable_sram:
	if (!MTK_SCPD_CAPS(pd, MTK_SCPD_SIMPLE_PWRSEQ) &&
	    !MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_SECURE_PWRSEQ))
		scpsys_sram_disable(pd);
err_disable_subsys_clks:
	if (!MTK_SCPD_CAPS(pd, MTK_SCPD_STRICT_BUS_PROTECTION))
		clk_bulk_disable_unprepare(pd->num_subsys_clks,
					   pd->subsys_clks);
err_pwr_ack:
	clk_bulk_disable_unprepare(pd->num_clks, pd->clks);
err_reg:
	scpsys_regulator_disable(pd->supply);
	return ret;
}

static int scpsys_power_off_internal(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	int ret;

	ret = scpsys_bus_protect_enable(pd, 0);
	if (ret < 0)
		return ret;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_SECURE_PWRSEQ)) {
		ret = scpsys_modem_sec_power_on(false);
		if (ret)
			return ret;
	} else if (!MTK_SCPD_CAPS(pd, MTK_SCPD_SIMPLE_PWRSEQ)) {
		ret = scpsys_sram_disable(pd);
		if (ret < 0)
			return ret;
	}

	if (pd->data->ext_buck_iso_offs && MTK_SCPD_CAPS(pd, MTK_SCPD_EXT_BUCK_ISO))
		regmap_set_bits(scpsys->base, pd->data->ext_buck_iso_offs,
				pd->data->ext_buck_iso_mask);

	clk_bulk_disable_unprepare(pd->num_subsys_clks, pd->subsys_clks);

	ret = scpsys_bus_protect_enable(pd, BUS_PROT_IGNORE_SUBCLK);
	if (ret < 0)
		return ret;

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_PWRSEQ))
		ret = scpsys_modem_pwrseq_off(pd);
	else if (MTK_SCPD_CAPS(pd, MTK_SCPD_SIMPLE_PWRSEQ))
		ret = scpsys_simple_pwrseq_off(pd);
	else if (!MTK_SCPD_CAPS(pd, MTK_SCPD_MODEM_SECURE_PWRSEQ))
		ret = scpsys_ctl_pwrseq_off(pd);

	if (ret < 0) {
		/* Re-enable clocks so that next power off doesn't break the refcount */
		int r = clk_bulk_prepare_enable(pd->num_subsys_clks, pd->subsys_clks);

		if (r)
			dev_warn(scpsys->dev, "Could not re-enable clocks: %d\n", r);

		return ret;
	}

	clk_bulk_disable_unprepare(pd->num_clks, pd->clks);

	scpsys_regulator_disable(pd->supply);

	return 0;
}

static int scpsys_power_off(struct generic_pm_domain *genpd)
{
	struct scpsys_domain *pd = container_of(genpd, struct scpsys_domain, genpd);

	return scpsys_power_off_internal(pd);
}

/* Runtime-PM consumers must pass this even when genpd still reports ON. */
static int scpsys_display_start(struct device *dev)
{
	struct scpsys_domain *pd;

	if (!dev->pm_domain)
		return -EINVAL;
	pd = to_scpsys_domain(pd_to_genpd(dev->pm_domain));
	if (READ_ONCE(pd->scpsys->display_faulted) || READ_ONCE(pd->hwv_faulted))
		return -EIO;
	if (pd->hwv_data)
		return READ_ONCE(pd->hwv_on) && READ_ONCE(pd->hwv_supply_held) &&
			READ_ONCE(pd->hwv_clks_held) ? 0 : -EHOSTDOWN;
	return READ_ONCE(pd->display_on) && READ_ONCE(pd->display_supply_held) &&
		READ_ONCE(pd->display_clks_held) && READ_ONCE(pd->display_subsys_held) ?
		0 : -EHOSTDOWN;
}

/* Always succeed: a failed stop would call the driver's resume without start. */
static int scpsys_display_stop(struct device *dev)
{
	return 0;
}

static int scpsys_display_sleep_check(struct device *dev, struct scpsys_domain **out)
{
	struct scpsys_domain *pd;

	if (!dev->pm_domain)
		return -EINVAL;
	pd = to_scpsys_domain(pd_to_genpd(dev->pm_domain));
	if (READ_ONCE(pd->scpsys->display_faulted) || READ_ONCE(pd->hwv_faulted))
		return -EIO;
	if (out)
		*out = pd;
	return 0;
}

/* Hibernation (and system sleep unless disp_system_sleep) stays refused. */
static int scpsys_display_sleep_refuse(struct device *dev)
{
	int ret = scpsys_display_sleep_check(dev, NULL);

	return ret ? ret : -EOPNOTSUPP;
}

static int scpsys_display_sleep_prepare(struct device *dev)
{
	struct scpsys_domain *pd;
	int ret = scpsys_display_sleep_check(dev, &pd);

	if (ret)
		return ret;
	if (!READ_ONCE(disp_system_sleep) || !pd->genpd_sleep_prepare)
		return -EOPNOTSUPP;
	return pd->genpd_sleep_prepare(dev);
}

/* Reached only after prepare passed: no genpd power transition here. */
static int scpsys_display_sleep_suspend_noirq(struct device *dev)
{
	int ret = scpsys_display_sleep_check(dev, NULL);

	return ret ? ret : pm_generic_suspend_noirq(dev);
}

static int scpsys_display_sleep_resume_noirq(struct device *dev)
{
	return pm_generic_resume_noirq(dev);
}

static int scpsys_display_attach(struct generic_pm_domain *genpd, struct device *dev)
{
	struct scpsys_domain *pd = to_scpsys_domain(genpd);

#ifdef CONFIG_PM_SLEEP
	/* Syscore bypasses the system-sleep prepare refusal. */
	if (dev->power.syscore)
		return -EOPNOTSUPP;
#endif
	return READ_ONCE(pd->scpsys->display_faulted) || READ_ONCE(pd->hwv_faulted) ?
		-EIO : 0;
}

static void scpsys_display_install_guards(struct scpsys_domain *pd)
{
	pd->genpd.attach_dev = scpsys_display_attach;
	pd->genpd.dev_ops.start = scpsys_display_start;
	pd->genpd.dev_ops.stop = scpsys_display_stop;
	/* Keep genpd's runtime callbacks: its identity checks compare their address. */
	pd->genpd_sleep_prepare = pd->genpd.domain.ops.prepare;
	pd->genpd.domain.ops.prepare = scpsys_display_sleep_prepare;
	pd->genpd.domain.ops.suspend_noirq = scpsys_display_sleep_suspend_noirq;
	pd->genpd.domain.ops.resume_noirq = scpsys_display_sleep_resume_noirq;
	pd->genpd.domain.ops.freeze_noirq = scpsys_display_sleep_refuse;
	pd->genpd.domain.ops.thaw_noirq = scpsys_display_sleep_refuse;
	pd->genpd.domain.ops.poweroff_noirq = scpsys_display_sleep_refuse;
	pd->genpd.domain.ops.restore_noirq = scpsys_display_sleep_refuse;
}

static struct
generic_pm_domain *scpsys_add_one_domain(struct scpsys *scpsys, struct device_node *node,
					 u8 *domains_idx, u8 *num_domains)
{
	const struct scpsys_domain_data *domain_data;
	const struct scpsys_hwv_domain_data *hwv_domain_data;
	struct scpsys_domain *pd;
	struct property *prop;
	const char *clk_name;
	bool subsys_seen = false;
	enum scpsys_mtcmos_type type;
	int i, ret, num_clks;
	struct clk *clk;
	int clk_ind = 0;
	u32 id;

	ret = of_property_read_u32(node, "reg", &id);
	if (ret) {
		dev_err(scpsys->dev, "%pOF: failed to retrieve domain id from reg: %d\n",
			node, ret);
		return ERR_PTR(-EINVAL);
	}

	type = scpsys_domain_type(scpsys->soc_data, id);
	if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_MIXED) {
		struct device_node *parent = of_get_parent(node);
		u32 parent_id = U32_MAX;

		if (parent != scpsys->dev->of_node)
			of_property_read_u32(parent, "reg", &parent_id);
		of_node_put(parent);
		if (!scpsys_domain_parent_valid(scpsys->soc_data, id, parent_id))
			return ERR_PTR(-EINVAL);
	}

	switch (type) {
	case SCPSYS_MTCMOS_TYPE_DIRECT_CTL:
		if (id >= scpsys->soc_data->num_domains) {
			dev_err(scpsys->dev, "%pOF: invalid domain id %d\n", node, id);
			return ERR_PTR(-EINVAL);
		}

		domain_data = &scpsys->soc_data->domains_data[id];
		hwv_domain_data = NULL;

		if (domain_data->sta_mask == 0) {
			dev_err(scpsys->dev, "%pOF: undefined domain id %d\n", node, id);
			return ERR_PTR(-EINVAL);
		}

		break;
	case SCPSYS_MTCMOS_TYPE_HW_VOTER:
		if (id >= scpsys->soc_data->num_hwv_domains) {
			dev_err(scpsys->dev, "%pOF: invalid HWV domain id %d\n", node, id);
			return ERR_PTR(-EINVAL);
		}

		domain_data = NULL;
		hwv_domain_data = &scpsys->soc_data->hwv_domains_data[id];

		break;
	default:
		return ERR_PTR(-EINVAL);
	}

	pd = devm_kzalloc(scpsys->dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return ERR_PTR(-ENOMEM);

	pd->data = domain_data;
	pd->hwv_data = hwv_domain_data;
	pd->scpsys = scpsys;
	if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_MIXED && hwv_domain_data) {
		pd->hwv_base = syscon_regmap_lookup_by_phandle(scpsys->dev->of_node,
							       "mediatek,hw-voter");
		if (IS_ERR(pd->hwv_base))
			return ERR_CAST(pd->hwv_base);
		if (pd->hwv_base == scpsys->base)
			return ERR_PTR(-EINVAL);
	}

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_DOMAIN_SUPPLY)) {
		pd->supply = devm_of_regulator_get_optional(scpsys->dev, node, "domain");
		if (IS_ERR(pd->supply))
			return dev_err_cast_probe(scpsys->dev, pd->supply,
				      "%pOF: failed to get power supply.\n",
				      node);
	}

	num_clks = of_clk_get_parent_count(node);
	if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_MIXED &&
	    (num_clks <= 0 || of_property_count_strings(node, "clock-names") != num_clks))
		return ERR_PTR(-EINVAL);
	if (num_clks > 0) {
		/* Calculate number of subsys_clks */
		of_property_for_each_string(node, "clock-names", prop, clk_name) {
			char *subsys;

			subsys = strchr(clk_name, '-');
			if (subsys) {
				pd->num_subsys_clks++;
				subsys_seen = true;
			} else {
				if (subsys_seen &&
				    scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_MIXED)
					return ERR_PTR(-EINVAL);
				pd->num_clks++;
			}
		}

		if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_MIXED &&
		    (!pd->num_clks || (domain_data &&
		     pd->num_subsys_clks < domain_data->min_subsys_clks)))
			return ERR_PTR(-EINVAL);

		pd->clks = devm_kcalloc(scpsys->dev, pd->num_clks, sizeof(*pd->clks), GFP_KERNEL);
		if (!pd->clks)
			return ERR_PTR(-ENOMEM);

		pd->subsys_clks = devm_kcalloc(scpsys->dev, pd->num_subsys_clks,
					       sizeof(*pd->subsys_clks), GFP_KERNEL);
		if (!pd->subsys_clks)
			return ERR_PTR(-ENOMEM);

	}

	for (i = 0; i < pd->num_clks; i++) {
		clk = of_clk_get(node, i);
		if (IS_ERR(clk)) {
			ret = PTR_ERR(clk);
			dev_err_probe(scpsys->dev, ret,
				      "%pOF: failed to get clk at index %d\n", node, i);
			goto err_put_clocks;
		}

		pd->clks[clk_ind++].clk = clk;
	}

	for (i = 0; i < pd->num_subsys_clks; i++) {
		clk = of_clk_get(node, i + clk_ind);
		if (IS_ERR(clk)) {
			ret = PTR_ERR(clk);
			dev_err_probe(scpsys->dev, ret,
				      "%pOF: failed to get clk at index %d\n", node,
				      i + clk_ind);
			goto err_put_subsys_clocks;
		}

		pd->subsys_clks[i].clk = clk;
	}

	if (scpsys->domains[id]) {
		ret = -EINVAL;
		dev_err(scpsys->dev,
			"power domain with id %d already exists, check your device-tree\n", id);
		goto err_put_subsys_clocks;
	}

	if (pd->data && pd->data->name)
		pd->genpd.name = pd->data->name;
	else if (pd->hwv_data && pd->hwv_data->name)
		pd->genpd.name = pd->hwv_data->name;
	else
		pd->genpd.name = node->name;

	if (type == SCPSYS_MTCMOS_TYPE_DIRECT_CTL) {
		if (scpsys->soc_data == &mt6878_display_scpsys_data) {
			if (!scpsys->retain_boot) {
				ret = scpsys_display_gates(pd, true);
				if (ret)
					goto err_put_subsys_clocks;
			}
			pd->genpd.power_off = scpsys_display_power_off;
			pd->genpd.power_on = scpsys_display_power_on;
		} else {
			pd->genpd.power_off = scpsys_power_off;
			pd->genpd.power_on = scpsys_power_on;
		}
	} else if (pd->hwv_base) {
		pd->genpd.power_off = scpsys_mixed_hwv_power_off;
		pd->genpd.power_on = scpsys_mixed_hwv_power_on;
	} else {
		pd->genpd.power_off = scpsys_hwv_power_off;
		pd->genpd.power_on = scpsys_hwv_power_on;

		/* HW-Voter code can be invoked in atomic context */
		pd->genpd.flags |= GENPD_FLAG_IRQ_SAFE;
	}

	/*
	 * Initially turn on all domains to make the domains usable
	 * with !CONFIG_PM and to get the hardware in sync with the
	 * software.  The unused domains will be switched off during
	 * late_init time.
	 */
	if (scpsys->retain_boot) {
		ret = scpsys_retain_boot(pd);
		if (ret)
			goto err_put_subsys_clocks;
	} else if (MTK_SCPD_CAPS(pd, MTK_SCPD_REQUIRE_OFF)) {
		ret = scpsys_require_off(pd);
		if (ret) {
			dev_err(scpsys->dev, "%pOF: domain must be quiescent/off: %d\n", node, ret);
			goto err_put_subsys_clocks;
		}
	} else if (MTK_SCPD_CAPS(pd, MTK_SCPD_KEEP_DEFAULT_OFF)) {
		bool domain_is_on;

		if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_HW_VOTER)
			domain_is_on = scpsys_hwv_domain_is_enable_done(pd);
		else
			domain_is_on = scpsys_domain_is_on(pd);

		if (domain_is_on)
			dev_warn(scpsys->dev,
				 "%pOF: A default off power domain has been ON\n", node);
	} else {
		ret = pd->genpd.power_on(&pd->genpd);
		if (ret < 0) {
			dev_err(scpsys->dev, "%pOF: failed to power on domain: %d\n", node, ret);
			goto err_put_subsys_clocks;
		}

		if (MTK_SCPD_CAPS(pd, MTK_SCPD_ALWAYS_ON))
			pd->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
	}

	if (MTK_SCPD_CAPS(pd, MTK_SCPD_ACTIVE_WAKEUP))
		pd->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;

	if (scpsys->soc_data == &mt6878_display_scpsys_data) {
		ret = pm_genpd_init(&pd->genpd, NULL, !pd->boot_retained);
		if (ret)
			goto err_put_subsys_clocks;
		scpsys_display_install_guards(pd);
	} else if (MTK_SCPD_CAPS(pd, MTK_SCPD_KEEP_DEFAULT_OFF)) {
		pm_genpd_init(&pd->genpd, NULL, true);
	} else {
		pm_genpd_init(&pd->genpd, NULL, false);
	}

	domains_idx[(*num_domains)++] = (u8) id;
	scpsys->domains[id] = &pd->genpd;

	return scpsys->pd_data.domains[id];

err_put_subsys_clocks:
	if (pd->boot_retained) {
		WRITE_ONCE(mt6878_boot_power_failed, true);
		return ERR_PTR(ret);
	}
	clk_bulk_put(pd->num_subsys_clks, pd->subsys_clks);
err_put_clocks:
	clk_bulk_put(pd->num_clks, pd->clks);
	return ERR_PTR(ret);
}

static int scpsys_add_subdomain(struct scpsys *scpsys, struct device_node *parent,
				u8 *domains_idx, u8 *num_domains)
{
	struct generic_pm_domain *child_pd, *parent_pd;
	struct device_node *child;
	int ret;

	for_each_child_of_node(parent, child) {
		u32 id;

		ret = of_property_read_u32(parent, "reg", &id);
		if (ret) {
			dev_err(scpsys->dev, "%pOF: failed to get parent domain id\n", child);
			goto err_put_node;
		}

		if (!scpsys->pd_data.domains[id]) {
			ret = -EINVAL;
			dev_err(scpsys->dev, "power domain with id %d does not exist\n", id);
			goto err_put_node;
		}

		parent_pd = scpsys->pd_data.domains[id];

		child_pd = scpsys_add_one_domain(scpsys, child, domains_idx, num_domains);
		if (IS_ERR(child_pd)) {
			ret = PTR_ERR(child_pd);
			dev_err_probe(scpsys->dev, ret, "%pOF: failed to get child domain id\n",
				      child);
			goto err_put_node;
		}

		/* recursive call to add all subdomains */
		ret = scpsys_add_subdomain(scpsys, child, domains_idx, num_domains);
		if (ret)
			goto err_put_node;

		ret = pm_genpd_add_subdomain(parent_pd, child_pd);
		if (ret) {
			dev_err(scpsys->dev, "failed to add %s subdomain to parent %s\n",
				child_pd->name, parent_pd->name);
			goto err_put_node;
		} else {
			dev_dbg(scpsys->dev, "%s add subdomain: %s\n", parent_pd->name,
				child_pd->name);
		}
	}

	return 0;

err_put_node:
	of_node_put(child);
	return ret;
}

static void scpsys_remove_one_domain(struct scpsys_domain *pd)
{
	struct scpsys *scpsys = pd->scpsys;
	int ret;

	/*
	 * We're in the error cleanup already, so we only complain,
	 * but won't emit another error on top of the original one.
	 */
	ret = pm_genpd_remove(&pd->genpd);
	if (ret < 0)
		dev_err(pd->scpsys->dev,
			"failed to remove domain '%s' : %d - state may be inconsistent\n",
			pd->genpd.name, ret);

	if (pd->boot_retained) {
		WRITE_ONCE(mt6878_boot_power_failed, true);
		/* Preserve acquired clock handles and critical boot references. */
		return;
	}
	if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_MIXED) {
		/* Probe cleanup: these domains were registered off, never powered. */
		WARN_ON(pd->hwv_clks_held || pd->hwv_supply_held || pd->hwv_lp_held);
	} else if (scpsys->soc_data->type == SCPSYS_MTCMOS_TYPE_HW_VOTER) {
		if (scpsys_hwv_domain_is_enable_done(pd))
			scpsys_hwv_power_off_internal(pd);
	} else {
		if (scpsys_domain_is_on(pd) || MTK_SCPD_CAPS(pd, MTK_SCPD_SIMPLE_PWRSEQ))
			scpsys_power_off_internal(pd);
	}

	clk_bulk_put(pd->num_clks, pd->clks);
	clk_bulk_put(pd->num_subsys_clks, pd->subsys_clks);
}

static void scpsys_domain_cleanup(struct scpsys *scpsys, u8 *domains_idx, u8 num_probed)
{
	struct generic_pm_domain *genpd;
	struct scpsys_domain *pd;
	unsigned int i, id;

	/* Retained boot domains go parent first (MM_INFRA unlinks DISP), others in reverse. */
	for (i = 0; i < num_probed; i++) {
		id = domains_idx[scpsys->retain_boot ? i : num_probed - 1 - i];
		genpd = scpsys->pd_data.domains[id];
		if (genpd) {
			pd = to_scpsys_domain(genpd);
			scpsys_remove_one_domain(pd);
		}
	}
}

static int scpsys_get_bus_protection_legacy(struct device *dev, struct scpsys *scpsys)
{
	const u8 bp_blocks[3] = {
		BUS_PROT_BLOCK_INFRA, BUS_PROT_BLOCK_SMI, BUS_PROT_BLOCK_INFRA_NAO
	};
	struct device_node *np = dev->of_node;
	struct device_node *node, *smi_np;
	int num_regmaps = 0, i, j;
	struct regmap *regmap[3];
	int ret = 0;

	/*
	 * Legacy code retrieves a maximum of three bus protection handles:
	 * some may be optional, or may not be, so the array of bp blocks
	 * that is normally passed in as platform data must be dynamically
	 * built in this case.
	 *
	 * Here, try to retrieve all of the regmaps that the legacy code
	 * supported and then count the number of the ones that are present,
	 * this makes it then possible to allocate the array of bus_prot
	 * regmaps and convert all to the new style handling.
	 */
	of_node_get(np);
	node = of_find_node_with_property(np, "mediatek,infracfg");
	if (node) {
		regmap[0] = syscon_regmap_lookup_by_phandle(node, "mediatek,infracfg");
		num_regmaps++;
		if (IS_ERR(regmap[0])) {
			ret = dev_err_probe(dev, PTR_ERR(regmap[0]),
					     "%pOF: failed to get infracfg regmap\n",
					     node);
			of_node_put(node);
			return ret;
		}
		of_node_put(node);
	} else {
		regmap[0] = NULL;
	}

	of_node_get(np);
	node = of_find_node_with_property(np, "mediatek,smi");
	if (node) {
		smi_np = of_parse_phandle(node, "mediatek,smi", 0);
		if (!smi_np) {
			of_node_put(node);
			return -ENODEV;
		}

		regmap[1] = device_node_to_regmap(smi_np);
		num_regmaps++;
		of_node_put(smi_np);
		if (IS_ERR(regmap[1])) {
			ret = dev_err_probe(dev, PTR_ERR(regmap[1]),
					     "%pOF: failed to get SMI regmap\n",
					     node);
			of_node_put(node);
			return ret;
		}
		of_node_put(node);
	} else {
		regmap[1] = NULL;
	}

	of_node_get(np);
	node = of_find_node_with_property(np, "mediatek,infracfg-nao");
	if (node) {
		regmap[2] = syscon_regmap_lookup_by_phandle(node, "mediatek,infracfg-nao");
		num_regmaps++;
		if (IS_ERR(regmap[2])) {
			ret = dev_err_probe(dev, PTR_ERR(regmap[2]),
					     "%pOF: failed to get infracfg regmap\n",
					     node);
			of_node_put(node);
			return ret;
		}
		of_node_put(node);
	} else {
		regmap[2] = NULL;
	}

	/* If no access controllers are needed, don't allocate and don't fail */
	if (num_regmaps == 0) {
		scpsys->bus_prot = NULL;
		return 0;
	}

	scpsys->bus_prot = devm_kmalloc_array(dev, num_regmaps,
					      sizeof(*scpsys->bus_prot), GFP_KERNEL);
	if (!scpsys->bus_prot)
		return -ENOMEM;

	for (i = 0, j = 0; i < ARRAY_SIZE(bp_blocks); i++) {
		enum scpsys_bus_prot_block bp_type;

		if (!regmap[i])
			continue;

		bp_type = bp_blocks[i];
		scpsys->bus_prot_index[bp_type] = j;
		scpsys->bus_prot[j] = regmap[i];

		j++;
	}

	return 0;
}

static int scpsys_get_bus_protection(struct device *dev, struct scpsys *scpsys)
{
	const struct scpsys_soc_data *soc = scpsys->soc_data;
	struct device_node *np = dev->of_node;
	int i, num_handles;

	num_handles = of_count_phandle_with_args(np, "access-controllers", NULL);
	if (num_handles < 0 || num_handles != soc->num_bus_prot_blocks)
		return dev_err_probe(dev, -EINVAL,
				     "Cannot get access controllers: expected %u, got %d\n",
				     soc->num_bus_prot_blocks, num_handles);

	scpsys->bus_prot = devm_kmalloc_array(dev, soc->num_bus_prot_blocks,
					      sizeof(*scpsys->bus_prot), GFP_KERNEL);
	if (!scpsys->bus_prot)
		return -ENOMEM;

	for (i = 0; i < soc->num_bus_prot_blocks; i++) {
		enum scpsys_bus_prot_block bp_type;
		struct device_node *node;

		node = of_parse_phandle(np, "access-controllers", i);
		if (!node)
			return -EINVAL;

		/*
		 * Index the bus protection regmaps so that we don't have to
		 * find the right one by type with a loop at every execution
		 * of power sequence(s).
		 */
		bp_type = soc->bus_prot_blocks[i];
		scpsys->bus_prot_index[bp_type] = i;

		scpsys->bus_prot[i] = device_node_to_regmap(node);
		of_node_put(node);
		if (IS_ERR_OR_NULL(scpsys->bus_prot[i]))
			return dev_err_probe(dev, scpsys->bus_prot[i] ?
					     PTR_ERR(scpsys->bus_prot[i]) : -ENXIO,
					     "Cannot get regmap for access controller %d\n", i);
	}

	return 0;
}

static const struct of_device_id scpsys_of_match[] = {
	{
		.compatible = "mediatek,mt6735-power-controller",
		.data = &mt6735_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6795-power-controller",
		.data = &mt6795_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6858-power-controller",
		.data = &mt6858_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6877-power-controller",
		.data = &mt6877_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6878-camera-power-controller",
		.data = &mt6878_camera_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6878-display-power-controller",
		.data = &mt6878_display_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6878-power-controller",
		.data = &mt6878_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6893-power-controller",
		.data = &mt6893_scpsys_data,
	},
	{
		.compatible = "mediatek,mt6897-power-controller",
		.data = &mt6897_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8167-power-controller",
		.data = &mt8167_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8173-power-controller",
		.data = &mt8173_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8183-power-controller",
		.data = &mt8183_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8186-power-controller",
		.data = &mt8186_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8188-power-controller",
		.data = &mt8188_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8189-power-controller",
		.data = &mt8189_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8192-power-controller",
		.data = &mt8192_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8195-power-controller",
		.data = &mt8195_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8196-power-controller",
		.data = &mt8196_scpsys_data,
	},
	{
		.compatible = "mediatek,mt8196-hfrp-power-controller",
		.data = &mt8196_hfrpsys_data,
	},
	{
		.compatible = "mediatek,mt8196-hwv-hfrp-power-controller",
		.data = &mt8196_hfrpsys_hwv_data,
	},
	{
		.compatible = "mediatek,mt8196-hwv-scp-power-controller",
		.data = &mt8196_scpsys_hwv_data,
	},
	{
		.compatible = "mediatek,mt8365-power-controller",
		.data = &mt8365_scpsys_data,
	},
	{ }
};

/*
 * The camera controller's top-level domains sit below a domain of another
 * controller (mm-infra, from the display controller), named by its own
 * power-domains property.
 */
static int scpsys_link_parent_domain(struct device_node *np)
{
	struct of_phandle_args parent, child = { .np = np, .args_count = 1 };
	int ret;

	ret = of_parse_phandle_with_args(np, "power-domains", "#power-domain-cells", 0, &parent);
	if (ret)
		return ret == -ENOENT ? 0 : ret;

	for_each_available_child_of_node_scoped(np, node) {
		ret = of_property_read_u32(node, "reg", &child.args[0]);
		if (!ret)
			ret = of_genpd_add_subdomain(&parent, &child);
		if (ret)
			break;
	}
	of_node_put(parent.np);

	return ret;
}

static int scpsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	const struct scpsys_soc_data *soc;
	struct device *parent;
	struct scpsys *scpsys;
	int num_domains, ret;
	u8 num_added_pds = 0;
	u8 *added_pds_idx;

	soc = of_device_get_match_data(&pdev->dev);
	if (!soc) {
		dev_err(&pdev->dev, "no power controller data\n");
		return -EINVAL;
	}

	if (soc->type == SCPSYS_MTCMOS_TYPE_MIXED)
		num_domains = max(soc->num_domains, soc->num_hwv_domains);
	else
		num_domains = soc->num_domains + soc->num_hwv_domains;

	scpsys = devm_kzalloc(dev, struct_size(scpsys, domains, num_domains), GFP_KERNEL);
	if (!scpsys)
		return -ENOMEM;

	/*
	 * Temporarily store the IDs of the power domains that are added as in
	 * case of a probe deferral this can be used to correctly cleanup all
	 * of what was added before.
	 *
	 * Note that this array is used only in the probe function and must be
	 * freed at the end, regardless of whether all of the power domains were
	 * probed successfully or any failure happened.
	 */
	added_pds_idx = devm_kmalloc_array(dev, num_domains, sizeof(*added_pds_idx), GFP_KERNEL);
	if (!added_pds_idx)
		return -ENOMEM;

	scpsys->dev = dev;
	scpsys->soc_data = soc;
	scpsys->retain_boot = of_property_read_bool(np, "mediatek,retain-boot-display");
	scpsys->boot_on_adoption = scpsys->retain_boot &&
		of_property_read_bool(np, "mediatek,boot-on-adoption");
	if (scpsys->retain_boot) {
		if (soc != &mt6878_display_scpsys_data)
			return -EINVAL;
		if (READ_ONCE(mt6878_boot_power_failed))
			return -EIO;
	}

	scpsys->pd_data.domains = scpsys->domains;
	scpsys->pd_data.num_domains = num_domains;

	parent = dev->parent;
	if (!parent) {
		dev_err(dev, "no parent for syscon devices\n");
		return -ENODEV;
	}

	scpsys->base = syscon_node_to_regmap(parent->of_node);
	if (IS_ERR(scpsys->base)) {
		dev_err(dev, "no regmap available\n");
		return PTR_ERR(scpsys->base);
	}

	if (of_find_property(np, "access-controllers", NULL))
		ret = scpsys_get_bus_protection(dev, scpsys);
	else
		ret = scpsys_get_bus_protection_legacy(dev, scpsys);

	if (ret)
		return ret;

	ret = -ENODEV;
	for_each_available_child_of_node_scoped(np, node) {
		struct generic_pm_domain *domain;

		domain = scpsys_add_one_domain(scpsys, node,
					       added_pds_idx, &num_added_pds);
		if (IS_ERR(domain)) {
			ret = PTR_ERR(domain);
			goto err_cleanup_domains;
		}

		ret = scpsys_add_subdomain(scpsys, node,
					   added_pds_idx, &num_added_pds);
		if (ret)
			goto err_cleanup_domains;
	}

	if (ret) {
		dev_dbg(dev, "no power domains present\n");
		return ret;
	}

	if (soc->type == SCPSYS_MTCMOS_TYPE_MIXED &&
	    !scpsys_domain_hierarchy_complete(scpsys)) {
		ret = -EINVAL;
		goto err_cleanup_domains;
	}

	ret = of_genpd_add_provider_onecell(np, &scpsys->pd_data);
	if (ret) {
		dev_err(dev, "failed to add provider: %d\n", ret);
		goto err_cleanup_domains;
	}

	ret = scpsys_link_parent_domain(np);
	if (ret) {
		of_genpd_del_provider(np);
		goto err_cleanup_domains;
	}

	devm_kfree(dev, added_pds_idx);
	return 0;

err_cleanup_domains:
	if (scpsys->retain_boot && scpsys->boot_acquisition_started)
		WRITE_ONCE(mt6878_boot_power_failed, true);
	scpsys_domain_cleanup(scpsys, added_pds_idx, num_added_pds);
	return ret;
}

static struct platform_driver scpsys_pm_domain_driver = {
	.probe = scpsys_probe,
	.driver = {
		.name = "mtk-power-controller",
		.suppress_bind_attrs = true,
		.of_match_table = scpsys_of_match,
	},
};
builtin_platform_driver(scpsys_pm_domain_driver);
