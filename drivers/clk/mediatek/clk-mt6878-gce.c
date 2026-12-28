// SPDX-License-Identifier: GPL-2.0-only
/* MT6878 display GCE hardware-voted gates. */

#include <dt-bindings/clock/mediatek,mt6878-display-voter.h>
#include <dt-bindings/clock/mediatek,mt6878-gce-clocks.h>
#include <dt-bindings/power/mediatek,mt6878-power.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/of_address.h>
#include <linux/of_clk.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#define GCE_VOTE_POLL_US		10
#define GCE_VOTE_TIMEOUT_US	100000

struct mt6878_gce_gate_desc {
	const char *name;
	u32 set;
	u32 clear;
	u32 done;
	u32 status;
	u32 mask;
};

struct mt6878_gce_clocks {
	struct device *dev;
	struct regmap *voter;
	void __iomem *base;
	struct clk *parent;
	bool faulted;
};

struct mt6878_gce_gate {
	struct clk_hw hw;
	struct mt6878_gce_clocks *clocks;
	const struct mt6878_gce_gate_desc *desc;
	bool held;
};

static const struct mt6878_gce_gate_desc mt6878_gce_gate_descs[] = {
	[CLK_MT6878_GCE_D] = {
		.name = "mt6878_gce_d", .set = 0x0, .clear = 0x4,
		.done = 0x1c00, .status = 0x100, .mask = BIT(0),
	},
	[CLK_MT6878_GCE_TIMER] = {
		.name = "mt6878_gce_timer", .set = 0x8, .clear = 0xc,
		.done = 0x1c04, .status = 0x110, .mask = BIT(17),
	},
};

#define to_gce_gate(_hw) container_of(_hw, struct mt6878_gce_gate, hw)

static int mt6878_gce_vote(struct mt6878_gce_gate *gate, bool on, bool *issued)
{
	const struct mt6878_gce_gate_desc *desc = gate->desc;
	struct mt6878_gce_clocks *clocks = gate->clocks;
	u32 val;
	int ret;

	*issued = false;
	ret = regmap_read_poll_timeout(clocks->voter, desc->done, val, val & desc->mask,
				       GCE_VOTE_POLL_US, GCE_VOTE_TIMEOUT_US);
	if (ret)
		return ret;

	if (!on) {
		/* The vendor sequence first clears the voter bus idle indication. */
		ret = regmap_read(clocks->voter, desc->clear, &val);
		if (ret)
			return ret;
	}

	*issued = true;
	ret = regmap_write(clocks->voter, on ? desc->set : desc->clear, desc->mask);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(clocks->voter, desc->set, val,
				       !!(val & desc->mask) == on,
				       GCE_VOTE_POLL_US, GCE_VOTE_TIMEOUT_US);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(clocks->voter, desc->done, val, val & desc->mask,
				       GCE_VOTE_POLL_US, GCE_VOTE_TIMEOUT_US);
	if (ret || !on)
		return ret;

	return readl_poll_timeout(clocks->base + desc->status, val, !(val & desc->mask),
				  GCE_VOTE_POLL_US, GCE_VOTE_TIMEOUT_US);
}

static void mt6878_gce_put(struct mt6878_gce_gate *gate)
{
	struct mt6878_gce_clocks *clocks = gate->clocks;

	clk_disable_unprepare(clocks->parent);
	/* Schedule idle outside the CCF prepare lock. */
	pm_runtime_put(clocks->dev);
	WRITE_ONCE(gate->held, false);
}

static int mt6878_gce_prepare(struct clk_hw *hw)
{
	struct mt6878_gce_gate *gate = to_gce_gate(hw);
	struct mt6878_gce_clocks *clocks = gate->clocks;
	bool issued, undone;
	int ret;

	if (clocks->faulted)
		return -EIO;

	/* A consumer must resume the supplier before taking the CCF lock. */
	ret = pm_runtime_get_if_in_use(clocks->dev);
	if (ret <= 0)
		return ret ? ret : -EHOSTDOWN;

	/* Keep an explicit parent reference if CCF unwinds after a fault. */
	ret = clk_prepare_enable(clocks->parent);
	if (ret) {
		pm_runtime_put(clocks->dev);
		return ret;
	}
	WRITE_ONCE(gate->held, true);

	ret = mt6878_gce_vote(gate, true, &issued);
	if (!ret)
		return 0;
	if (issued && mt6878_gce_vote(gate, false, &undone)) {
		clocks->faulted = true;
		dev_err(clocks->dev, "GCE vote rollback failed; retaining power and parent clock\n");
		return ret;
	}

	mt6878_gce_put(gate);
	return ret;
}

static void mt6878_gce_unprepare(struct clk_hw *hw)
{
	struct mt6878_gce_gate *gate = to_gce_gate(hw);
	struct mt6878_gce_clocks *clocks = gate->clocks;
	bool issued;

	if (!gate->held || clocks->faulted)
		return;
	if (mt6878_gce_vote(gate, false, &issued)) {
		clocks->faulted = true;
		dev_err(clocks->dev, "GCE unvote failed; retaining power and parent clock\n");
		return;
	}

	mt6878_gce_put(gate);
}

static int mt6878_gce_is_prepared(struct clk_hw *hw)
{
	return READ_ONCE(to_gce_gate(hw)->held);
}

static const struct clk_ops mt6878_gce_clk_ops = {
	.prepare = mt6878_gce_prepare,
	.unprepare = mt6878_gce_unprepare,
	.is_prepared = mt6878_gce_is_prepared,
};

static int mt6878_gce_check_supplier(struct device_node *np, const char *property,
				     const char *cells, const char *compatible, u32 id)
{
	struct of_phandle_args args;
	int ret;

	if (of_count_phandle_with_args(np, property, cells) != 1)
		return -EINVAL;
	ret = of_parse_phandle_with_args(np, property, cells, 0, &args);
	if (ret)
		return ret;
	ret = of_device_is_available(args.np) && of_device_is_compatible(args.np, compatible) &&
		args.args_count == 1 && args.args[0] == id ? 0 : -EINVAL;
	of_node_put(args.np);

	return ret;
}

static struct regmap *mt6878_gce_get_voter(struct device_node *np)
{
	struct device_node *voter;
	struct resource res;
	struct regmap *map;
	int ret;

	voter = of_parse_phandle(np, "mediatek,hardware-voter", 0);
	if (!voter)
		return ERR_PTR(-EINVAL);
	ret = of_address_to_resource(voter, 0, &res);
	if (ret || !of_device_is_available(voter) ||
	    !of_device_is_compatible(voter, "mediatek,mt6878-hwv") ||
	    res.start != 0x10320000 || resource_size(&res) < 0x2000)
		map = ERR_PTR(ret ? ret : -EINVAL);
	else
		map = syscon_node_to_regmap(voter);
	of_node_put(voter);

	return map;
}

static int mt6878_gce_check_idle(struct regmap *voter, const struct mt6878_gce_gate_desc *desc)
{
	u32 val;
	int ret;

	ret = regmap_read(voter, desc->set, &val);
	if (ret || val & desc->mask)
		return ret ?: -EBUSY;
	ret = regmap_read(voter, desc->done, &val);
	if (ret)
		return ret;

	return val & desc->mask ? 0 : -EBUSY;
}

static void mt6878_gce_unregister(void *hw)
{
	clk_hw_unregister(hw);
}

static int mt6878_gce_register_gate(struct mt6878_gce_clocks *clocks,
				    struct clk_hw_onecell_data *data, unsigned int id)
{
	const struct mt6878_gce_gate_desc *desc = &mt6878_gce_gate_descs[id];
	struct device *dev = clocks->dev;
	struct clk_parent_data parent = { .fw_name = "mminfra" };
	struct clk_init_data init = {
		.name = desc->name,
		.ops = &mt6878_gce_clk_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct mt6878_gce_gate *gate;
	int ret;

	gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
	if (!gate)
		return -ENOMEM;
	gate->desc = desc;
	gate->clocks = clocks;
	gate->hw.init = &init;

	/* Keep CCF from automatically resuming this provider under its lock. */
	ret = of_clk_hw_register(dev->of_node, &gate->hw);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6878_gce_unregister, &gate->hw);
	if (ret)
		return ret;
	data->hws[id] = &gate->hw;

	return 0;
}

static int mt6878_gce_clocks_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct mt6878_gce_clocks *clocks;
	struct clk_hw_onecell_data *data;
	struct resource *res;
	unsigned int id;
	int ret;

	for_each_compatible_node_scoped(node, NULL, "mediatek,mt6878-mminfra_config")
		if (of_device_is_available(node))
			return dev_err_probe(dev, -EBUSY,
					     "legacy MM_INFRA clock provider is enabled\n");

	ret = mt6878_gce_check_supplier(np, "power-domains", "#power-domain-cells",
					"mediatek,mt6878-display-power-controller",
					MT6878_POWER_DOMAIN_MM_INFRA);
	if (ret || !dev->pm_domain)
		return ret ?: -EINVAL;
	ret = mt6878_gce_check_supplier(np, "clocks", "#clock-cells",
					"mediatek,mt6878-display-clock-voter",
					CLK_MT6878_MMINFRA_VOTE);
	if (ret)
		return ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x1e800000 || resource_size(res) != 0x1000 ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	clocks = devm_kzalloc(dev, sizeof(*clocks), GFP_KERNEL);
	if (!clocks)
		return -ENOMEM;
	clocks->dev = dev;
	clocks->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(clocks->base))
		return PTR_ERR(clocks->base);
	clocks->voter = mt6878_gce_get_voter(np);
	if (IS_ERR(clocks->voter))
		return PTR_ERR(clocks->voter);
	clocks->parent = devm_clk_get(dev, "mminfra");
	if (IS_ERR(clocks->parent))
		return dev_err_probe(dev, PTR_ERR(clocks->parent),
				     "missing MM_INFRA vote parent\n");

	for (id = 0; id < ARRAY_SIZE(mt6878_gce_gate_descs); id++) {
		if (!mt6878_gce_gate_descs[id].mask)
			continue;
		ret = mt6878_gce_check_idle(clocks->voter, &mt6878_gce_gate_descs[id]);
		if (ret)
			return dev_err_probe(dev, ret, "GCE vote must be idle before probe\n");
	}
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	data = devm_kzalloc(dev, struct_size(data, hws, ARRAY_SIZE(mt6878_gce_gate_descs)),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = ARRAY_SIZE(mt6878_gce_gate_descs);
	for (id = 0; id < data->num; id++) {
		if (!mt6878_gce_gate_descs[id].mask) {
			data->hws[id] = ERR_PTR(-ENOENT);
			continue;
		}
		ret = mt6878_gce_register_gate(clocks, data, id);
		if (ret)
			return ret;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id mt6878_gce_clocks_of_match[] = {
	{ .compatible = "mediatek,mt6878-gce-clocks" },
	{ }
};

/* Fixed built-in provider; ambiguous clock votes retain resources until reboot. */
static struct platform_driver mt6878_gce_clocks_driver = {
	.probe = mt6878_gce_clocks_probe,
	.driver = {
		.name = "mt6878-gce-clocks",
		.of_match_table = mt6878_gce_clocks_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6878_gce_clocks_driver);
