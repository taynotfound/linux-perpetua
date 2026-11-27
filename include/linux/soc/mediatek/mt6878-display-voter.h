/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MT6878_DISPLAY_VOTER_H
#define __LINUX_SOC_MT6878_DISPLAY_VOTER_H

#include <linux/errno.h>
#include <linux/kconfig.h>
struct clk;

#if IS_REACHABLE(CONFIG_COMMON_CLK_MT6878)
int mt6878_display_vote_check_boot(struct clk *clk, unsigned int index);
int mt6878_display_vote_retain_boot(struct clk *clk);
#else
static inline int mt6878_display_vote_check_boot(struct clk *clk, unsigned int index)
{
	return -EOPNOTSUPP;
}

static inline int mt6878_display_vote_retain_boot(struct clk *clk)
{
	return -EOPNOTSUPP;
}
#endif
#endif
