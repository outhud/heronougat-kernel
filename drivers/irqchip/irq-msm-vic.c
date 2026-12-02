// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM7x00A apps interrupt controller ("VIC", 64 lines, not an ARM PL190).
 *
 * Source: 3.4 arch/arm/mach-msm/irq.c (registers, level/edge handling) and entry-macro.S (the
 *         pending-vector read sequence: 0xD0, then 0xD4, -1 = none).
 * Why:    6.x has no driver for it. The Hero FIQ watchdog (hero_crumb.wdog) routes line 8 (DGT
 *         match) to FIQ before init_IRQ, so lines already selected for FIQ keep their routing,
 *         type, polarity and enable here; everything else is reset to IRQ/level/high/disabled.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <asm/exception.h>

#define VIC_INT_SELECT0		0x00	/* 1: FIQ */
#define VIC_INT_EN0		0x10
#define VIC_INT_ENCLEAR0	0x20
#define VIC_INT_ENSET0		0x30
#define VIC_INT_TYPE0		0x40	/* 1: edge */
#define VIC_INT_POLARITY0	0x50	/* 1: negative */
#define VIC_INT_MASTEREN	0x64	/* 1: IRQ, 2: FIQ */
#define VIC_CONFIG		0x68	/* 1: ARM1136 vectored interface (unused) */
#define VIC_INT_CLEAR0		0xb0
#define VIC_IRQ_VEC_RD		0xd0
#define VIC_IRQ_VEC_PEND_RD	0xd4
#define VIC_NR			64
#define REG(off, hw)		(vic_base + (off) + (((hw) & 32) ? 4 : 0))
#define BIT32(hw)		(1u << ((hw) & 31))

static void __iomem *vic_base;
static struct irq_domain *vic_domain;
static u32 vic_type[2], vic_pol[2];
static DEFINE_RAW_SPINLOCK(vic_lock);

static void vic_ack(struct irq_data *d)
{
	writel_relaxed(BIT32(d->hwirq), REG(VIC_INT_CLEAR0, d->hwirq));
}

static void vic_mask(struct irq_data *d)
{
	writel_relaxed(BIT32(d->hwirq), REG(VIC_INT_ENCLEAR0, d->hwirq));
}

static void vic_unmask(struct irq_data *d)
{
	writel_relaxed(BIT32(d->hwirq), REG(VIC_INT_ENSET0, d->hwirq));
}

static int vic_set_type(struct irq_data *d, unsigned int type)
{
	unsigned int i = d->hwirq >= 32;
	u32 b = BIT32(d->hwirq);
	unsigned long flags;

	raw_spin_lock_irqsave(&vic_lock, flags);
	if (type & (IRQ_TYPE_EDGE_FALLING | IRQ_TYPE_LEVEL_LOW))
		vic_pol[i] |= b;
	else
		vic_pol[i] &= ~b;
	if (type & IRQ_TYPE_EDGE_BOTH) {
		vic_type[i] |= b;
		irq_set_handler_locked(d, handle_edge_irq);
	} else {
		vic_type[i] &= ~b;
		irq_set_handler_locked(d, handle_level_irq);
	}
	writel_relaxed(vic_pol[i], REG(VIC_INT_POLARITY0, d->hwirq));
	writel_relaxed(vic_type[i], REG(VIC_INT_TYPE0, d->hwirq));
	raw_spin_unlock_irqrestore(&vic_lock, flags);
	return 0;
}

static struct irq_chip vic_chip = {
	.name		= "msm-vic",
	.irq_ack	= vic_ack,
	.irq_mask	= vic_mask,
	.irq_unmask	= vic_unmask,
	.irq_set_type	= vic_set_type,
	.flags		= IRQCHIP_SKIP_SET_WAKE,
};

static int vic_map(struct irq_domain *d, unsigned int irq, irq_hw_number_t hw)
{
	irq_set_chip_and_handler(irq, &vic_chip, handle_level_irq);
	irq_set_probe(irq);
	return 0;
}

static const struct irq_domain_ops vic_ops = {
	.map	= vic_map,
	.xlate	= irq_domain_xlate_twocell,
};

/*
 * Per-line handler counts (+ [VIC_NR] = handler entries) and an in-handler flag, read by the Hero FIQ
 * poll (hero_crumb.c). Under SD PIO traffic this VIC sometimes stops raising nIRQ with enabled lines
 * pending (L6 t15-t20); popping VEC_WR here at the end of each pass never saw it (t19, eoi=0): the
 * stall arises after we return, so the 100 ms FIQ poll restarts the VIC from outside.
 */
u32 hero_vic_count[VIC_NR + 1];
volatile u32 hero_vic_in_handler;	/* the FIQ poll must not unstick a VIC we are serving */

static void __exception_irq_entry vic_handle_irq(struct pt_regs *regs)
{
	unsigned int n;

	hero_vic_in_handler = 1;
	hero_vic_count[VIC_NR]++;
	for (n = 0; n < VIC_NR; n++) {
		u32 hw;

		readl_relaxed(vic_base + VIC_IRQ_VEC_RD);	/* 3.4 entry-macro: 0xD0 first */
		hw = readl_relaxed(vic_base + VIC_IRQ_VEC_PEND_RD);
		if (hw >= VIC_NR)	/* 0xffffffff: nothing pending */
			break;
		hero_vic_count[hw]++;
		generic_handle_domain_irq(vic_domain, hw);
	}
	hero_vic_in_handler = 0;
}

static int __init msm_vic_of_init(struct device_node *node, struct device_node *parent)
{
	unsigned int i;

	vic_base = of_iomap(node, 0);
	if (!vic_base)
		return -ENOMEM;
	for (i = 0; i < 2; i++) {
		u32 fiq = readl_relaxed(vic_base + VIC_INT_SELECT0 + 4 * i);
		u32 en = readl_relaxed(vic_base + VIC_INT_EN0 + 4 * i) & fiq;

		vic_type[i] = readl_relaxed(vic_base + VIC_INT_TYPE0 + 4 * i) & fiq;
		vic_pol[i] = readl_relaxed(vic_base + VIC_INT_POLARITY0 + 4 * i) & fiq;
		writel_relaxed(~fiq, vic_base + VIC_INT_ENCLEAR0 + 4 * i);	/* FIQ lines keep 'en' */
		writel_relaxed(vic_type[i], vic_base + VIC_INT_TYPE0 + 4 * i);
		writel_relaxed(vic_pol[i], vic_base + VIC_INT_POLARITY0 + 4 * i);
		writel_relaxed(~fiq, vic_base + VIC_INT_CLEAR0 + 4 * i);
		if (fiq)
			pr_info("msm-vic: bank %u: FIQ lines 0x%08x kept (enabled 0x%08x)\n", i, fiq, en);
	}
	writel_relaxed(0, vic_base + VIC_CONFIG);
	writel_relaxed(1 | (readl_relaxed(vic_base + VIC_INT_MASTEREN) & 2), vic_base + VIC_INT_MASTEREN);
	vic_domain = irq_domain_create_linear(of_fwnode_handle(node), VIC_NR, &vic_ops, NULL);
	if (!vic_domain)
		return -ENOMEM;
	set_handle_irq(vic_handle_irq);
	pr_info("msm-vic: %d lines at %pOF\n", VIC_NR, node);
	return 0;
}
IRQCHIP_DECLARE(msm7x00_vic, "qcom,msm7x00-vic", msm_vic_of_init);
