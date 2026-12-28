// SPDX-License-Identifier: GPL-2.0-only
/* CMF Phone 1 modem resources inherited from LK. */
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include "cmf-md-sequence.h"

struct cmf_md_domain {
	struct generic_pm_domain genpd;
	struct cmf_md_maps maps;
	struct task_struct *caller;
	bool requested_on;
	int error;
	struct device *dev;
};

static int cmf_md_transition(struct generic_pm_domain *genpd, bool on)
{
	struct cmf_md_domain *md = container_of(genpd, struct cmf_md_domain, genpd);

	if (READ_ONCE(md->caller) != current || md->requested_on != on)
		return -EBUSY;
	if (!md->error) {
		md->error = cmf_md_switch(&md->maps, on);
		if (md->error)
			dev_err(md->dev, "MD power %s failed: %d; reboot to recover\n",
				on ? "on" : "off", md->error);
	}
	return md->error;
}

static int cmf_md_on(struct generic_pm_domain *genpd)
{
	return cmf_md_transition(genpd, true);
}

static int cmf_md_off(struct generic_pm_domain *genpd)
{
	return cmf_md_transition(genpd, false);
}

/* The caller serializes commands with CCCI's FSM mutex. Only its synchronous
 * runtime-PM operation may switch MD; probing and genpd idle work cannot.
 */
int cmf_md_runtime_switch(struct device *dev, bool on);
int cmf_md_runtime_switch(struct device *dev, bool on)
{
	struct generic_pm_domain *genpd;
	struct cmf_md_domain *md;
	unsigned int value;
	int ret;

	if (!dev->pm_domain)
		return -ENODEV;
	genpd = pd_to_genpd(dev->pm_domain);
	if (genpd->power_off != cmf_md_off)
		return -ENODEV;
	md = container_of(genpd, struct cmf_md_domain, genpd);
	if (md->error)
		return md->error;
	md->requested_on = on;
	WRITE_ONCE(md->caller, current);
	ret = on ? pm_runtime_resume_and_get(dev) : pm_runtime_put_sync(dev);
	WRITE_ONCE(md->caller, NULL);
	if (ret < 0 || md->error)
		return ret < 0 ? ret : md->error;
	ret = regmap_read(md->maps.spm, 0xe00, &value);
	if (!ret && !!(value & BIT(30)) != on)
		ret = -EIO;
	if (ret) {
		md->error = ret;
		if (on)
			pm_runtime_put_noidle(dev);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(cmf_md_runtime_switch);

/*
 * The modem rails as LK starts them. The MT6363 regulator driver owns them;
 * this only checks that LK handed them over on and at these selectors.
 */
static const struct cmf_md_rail {
	const char *name;
	unsigned int enable_reg, enable_mask, vsel_reg, vsel_mask, start_sel;
} rails[] = {
	{ "vbuck1", 0x240, BIT(1), 0x24d, 0xff, 0x70 },
	{ "vbuck2", 0x240, BIT(2), 0x24e, 0xff, 0x80 },
	{ "vsram-modem", 0x243, BIT(6), 0x25a, 0x7f, 0x40 },
};

static void cmf_md_remove_domain(void *domain)
{
	pm_genpd_remove(domain);
}

static void cmf_md_remove_provider(void *node)
{
	of_genpd_del_provider(node);
}

static int cmf_md_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regmap *pmic;
	struct cmf_md_domain *md;
	struct generic_pm_domain *domain;
	bool switchable = of_device_is_compatible(dev->of_node,
					"cmf,mt6878-switchable-modem-resources");
	struct regmap *spm;
	unsigned int value;
	int i, ret;

	pmic = dev_get_regmap(dev->parent, NULL);
	if (!pmic)
		return -EPROBE_DEFER;

	ret = regmap_read(pmic, 0x000b, &value);
	if (ret || value != 0x63)
		return dev_err_probe(dev, ret ?: -ENODEV, "MT6363 chip ID\n");

	spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,scpsys");
	if (IS_ERR(spm))
		return dev_err_probe(dev, PTR_ERR(spm), "SPM regmap\n");
	ret = regmap_read(spm, 0xe00, &value);
	if (ret || !(value & BIT(30)))
		return dev_err_probe(dev, ret ?: -ENODEV, "missing inherited MD power ACK\n");

	/* Check all inherited selectors before the regulator driver applies constraints. */
	if (switchable) {
		for (i = 0; i < ARRAY_SIZE(rails); i++) {
			ret = regmap_read(pmic, rails[i].enable_reg, &value);
			if (ret || !(value & rails[i].enable_mask))
				return dev_err_probe(dev, ret ?: -ENODEV, "%s disabled\n", rails[i].name);
			ret = regmap_read(pmic, rails[i].vsel_reg, &value);
			if (ret || (value & rails[i].vsel_mask) != rails[i].start_sel)
				return dev_err_probe(dev, ret ?: -ERANGE, "%s selector\n", rails[i].name);
		}
	}

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	domain = &md->genpd;
	domain->name = "cmf-md-lk";
	domain->flags = GENPD_FLAG_ALWAYS_ON | GENPD_FLAG_ACTIVE_WAKEUP;
	if (switchable) {
		md->maps.spm = spm;
		md->dev = dev;
		md->maps.infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
		if (IS_ERR(md->maps.infra))
			return PTR_ERR(md->maps.infra);
		md->maps.emi = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,nemicfg");
		if (IS_ERR(md->maps.emi))
			return PTR_ERR(md->maps.emi);
		domain->name = "cmf-md";
		domain->flags = GENPD_FLAG_ACTIVE_WAKEUP;
		domain->power_on = cmf_md_on;
		domain->power_off = cmf_md_off;
	}
	ret = pm_genpd_init(domain, NULL, false);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, cmf_md_remove_domain, domain);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, domain);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, cmf_md_remove_provider, dev->of_node);
}

static const struct of_device_id cmf_md_match[] = {
	{ .compatible = "cmf,mt6878-lk-modem-resources" },
	{ .compatible = "cmf,mt6878-switchable-modem-resources" },
	{}
};
MODULE_DEVICE_TABLE(of, cmf_md_match);

/* Static boot tree, with the attached provider retained until reboot. */
static struct platform_driver cmf_md_driver = {
	.probe = cmf_md_probe,
	.driver = {
		.name = "cmf-md-resources",
		.of_match_table = cmf_md_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(cmf_md_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("CMF Phone 1 inherited modem resource inspection");
