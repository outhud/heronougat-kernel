// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x00A proc_comm: the apps <-> modem command mailbox in SMEM (0x01f00000).
 *
 * Source: 3.4 arch/arm/mach-msm/proc_comm.c + Hero M4 0005/0007 (crumb every call, bounded waits).
 * Why:    clocks, regulators, GPIO/TLMM config and resets all go through the modem. A silent modem
 *         spun forever in the vendor code (with IRQs off): here every wait is bounded at 15 s
 *         (HC_TIMEOUT pcom_ready/pcom_done + panic -> restart chain), and every call leaves
 *         HC_PCOM / HC_PCOM_DONE records, so a stuck handshake names its command.
 *         Uses the board's static map of SMEM (HC_IO_SMEM) and the A2M interrupt in CSR.
 */
#include <linux/kernel.h>
#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/export.h>
#include <linux/hero_crumb.h>
#include "pcom.h"

#define APP_COMMAND	0x00
#define APP_STATUS	0x04
#define APP_DATA1	0x08
#define APP_DATA2	0x0c
#define MDM_COMMAND	0x10
#define MDM_STATUS	0x14
#define PCOM_CMD_IDLE	0
#define PCOM_CMD_DONE	1
#define PCOM_READY	1
#define PCOM_CMD_FAIL	4
#define A2M_PCOM	((void __iomem *)(HC_IO_CSR + 0x400 + 6 * 4))

static DEFINE_RAW_SPINLOCK(pcom_lock);

static void pcom_wait(void __iomem *addr, u32 value, unsigned int what, unsigned int cmd)
{
	struct hero_crumb_wait w;

	hero_crumb_wait_start(&w);
	while (readl(addr) != value)
		if (hero_crumb_wait_expired(&w, HC_PCOM_TIMEOUT_MS))
			hero_crumb_timeout(what, ((cmd & 0xff) << 16) | (readl(addr) & 0xffff), 1);
}

int msm_proc_comm(unsigned int cmd, unsigned int *data1, unsigned int *data2)
{
	void __iomem *b = (void __iomem *)HC_IO_SMEM;
	unsigned long flags;
	int ret;

	hero_crumb_arg(HC_PCOM, (cmd & 0xffff) | ((data1 ? *data1 : 0) << 16));
	if (!hero_crumb_sub(HCS_PCOM)) {
		hero_crumb_arg(HC_PCOM_DONE, (cmd & 0xffff) | (0xbb << 16));
		return -EIO;
	}
	raw_spin_lock_irqsave(&pcom_lock, flags);
	pcom_wait(b + MDM_STATUS, PCOM_READY, HCT_PCOM_READY, cmd);
	writel(cmd, b + APP_COMMAND);
	writel(data1 ? *data1 : 0, b + APP_DATA1);
	writel(data2 ? *data2 : 0, b + APP_DATA2);
	writel(1, A2M_PCOM);
	pcom_wait(b + APP_COMMAND, PCOM_CMD_DONE, HCT_PCOM_DONE, cmd);
	if (readl(b + APP_STATUS) != PCOM_CMD_FAIL) {
		if (data1)
			*data1 = readl(b + APP_DATA1);
		if (data2)
			*data2 = readl(b + APP_DATA2);
		ret = 0;
	} else {
		ret = -EIO;
	}
	writel(PCOM_CMD_IDLE, b + APP_COMMAND);
	raw_spin_unlock_irqrestore(&pcom_lock, flags);
	hero_crumb_arg(HC_PCOM_DONE, (cmd & 0xffff) | ((ret & 0xff) << 16) |
		       (((data1 ? *data1 : 0) & 0xff) << 24));
	return ret;
}
EXPORT_SYMBOL_GPL(msm_proc_comm);

/* the modem boots from scratch after HBOOT's handoff: READY comes seconds later (M4 4d) */
int msm_proc_comm_wait_ready(void)
{
	void __iomem *b = (void __iomem *)HC_IO_SMEM;
	struct hero_crumb_wait w;

	hero_crumb_wait_start(&w);
	while (readl(b + MDM_STATUS) != PCOM_READY)
		if (hero_crumb_wait_expired(&w, HC_PCOM_TIMEOUT_MS)) {
			hero_crumb_timeout(HCT_PCOM_READY, 0xff0000 | (readl(b + MDM_STATUS) & 0xffff), 0);
			return -ETIMEDOUT;
		}
	hero_crumb_arg(HC_PCOM_DONE, 0xfe | ((w.el / (HC_CCNT_HZ / 1000)) << 8));
	return 0;
}

/* TLMM pin function/pull/drive through the modem (3.4 PCOM_GPIO_CFG encoding) */
int msm_gpio_tlmm_config(unsigned int cfg)
{
	return msm_proc_comm(PCOM_RPC_GPIO_TLMM_CONFIG_EX, &cfg, NULL);
}
EXPORT_SYMBOL_GPL(msm_gpio_tlmm_config);
