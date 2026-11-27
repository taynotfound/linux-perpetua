/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6878_DISPLAY_GATES_H
#define __LINUX_SOC_MEDIATEK_MT6878_DISPLAY_GATES_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct clk;

#if IS_REACHABLE(CONFIG_COMMON_CLK_MT6878)
/* smi: 0 = MM SMI_COMMON, 1 = MDP SMI0. Caller owns DISP or its transition. */
int mt6878_display_gate_retain_boot(struct clk *clk);
int mt6878_display_gates_check(struct clk *clk, unsigned int smi, bool idle);
/* Stage 82: held-gate count (optionally logged) and DISP power-loss notice. */
int mt6878_display_gates_held(struct clk *clk, bool log);
int mt6878_display_gates_power_lost(struct clk *clk);
#else
static inline int mt6878_display_gate_retain_boot(struct clk *clk)
{
	return -EOPNOTSUPP;
}

static inline int mt6878_display_gates_check(struct clk *clk, unsigned int smi, bool idle)
{
	return -EOPNOTSUPP;
}

static inline int mt6878_display_gates_held(struct clk *clk, bool log)
{
	return -EOPNOTSUPP;
}

static inline int mt6878_display_gates_power_lost(struct clk *clk)
{
	return -EOPNOTSUPP;
}
#endif

#endif
