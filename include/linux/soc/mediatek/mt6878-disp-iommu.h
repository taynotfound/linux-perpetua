/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_MEDIATEK_MT6878_DISP_IOMMU_H
#define __LINUX_SOC_MEDIATEK_MT6878_DISP_IOMMU_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_MTK_SCPSYS_PM_DOMAINS)
void mt6878_disp_iommu_schedule_attach(void);
bool mt6878_disp_iommu_attached(void);
int mt6878_disp_iommu_reapply(void);
#else
static inline void mt6878_disp_iommu_schedule_attach(void) { }
static inline bool mt6878_disp_iommu_attached(void) { return false; }
static inline int mt6878_disp_iommu_reapply(void) { return 0; }
#endif

#endif
