/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MSM7X00_PCOM_H
#define _MSM7X00_PCOM_H
/* proc_comm commands (3.4 arch/arm/mach-msm/proc_comm.h, enum from 0) */
#define PCOM_RESET_CHIP			3
#define PCOM_CLKCTL_RPC_ENABLE		20
#define PCOM_CLKCTL_RPC_DISABLE		21
#define PCOM_CLKCTL_RPC_SET_RATE	24
#define PCOM_CLKCTL_RPC_MIN_RATE	25
#define PCOM_CLKCTL_RPC_RATE		27
#define PCOM_CLKCTL_RPC_PLL_REQUEST	28
#define PCOM_CLKCTL_RPC_ENABLED		29
#define PCOM_VREG_SWITCH		30
#define PCOM_VREG_SET_LEVEL		31
#define PCOM_RPC_GPIO_TLMM_CONFIG_EX	37
#define PCOM_MSM_HSUSB_PHY_RESET	102
#define PCOM_CLKCTL_RPC_RESET_ASSERT	110
#define PCOM_CLKCTL_RPC_RESET_DEASSERT	111
#include <linux/hero_pcom.h>
/* clk-pcom.c: EBI1 minimum for a CPU level (acpuclock-hero.c), with the hero_clk.ebi1_min_khz floor */
long hero_clk_ebi1_level(unsigned int level_khz);
#endif
