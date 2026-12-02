/* SPDX-License-Identifier: GPL-2.0 */
/* LTS: the 3.4 mach-msm base addresses the SMD/RPC code uses, on the board's static map (hero_crumb.h) */
#ifndef _HERO_LTS_MSM_IOMAP_H
#define _HERO_LTS_MSM_IOMAP_H
#include <linux/hero_crumb.h>
#define MSM_SHARED_RAM_BASE	((void __iomem *)HC_IO_SMEM)
#define MSM_SHARED_RAM_PHYS	HC_PHYS_SMEM
#define MSM_SHARED_RAM_SIZE	0x00100000
#define MSM_CSR_BASE		((void __iomem *)HC_IO_CSR)
#endif
