// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM7x00A apps timers: GPT (32768 Hz, one-shot clockevent, IRQ 7) and DGT (19.2 MHz,
 * clocksource + sched_clock; the low 5 bits are unreliable on 7x01: use count >> 5 = 600 kHz).
 *
 * Source: 3.4 arch/arm/mach-msm/timer.c (cpu_is_msm7x01 branch), Hero hero_crumb_tick hook (M4 0007).
 * Why:    timer-qcom.c covers the later (per-CPU, KPSS) layout only. The tick also kicks the Hero FIQ
 *         watchdog and runs the boot-stall check (hero_crumb_tick); the DGT MATCH register belongs to
 *         the watchdog, this driver only reads COUNT.
 */
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/irqdomain.h>
#include <linux/sched_clock.h>
#include <linux/hero_crumb.h>

#define TIMER_MATCH_VAL		0x00
#define TIMER_COUNT_VAL		0x04
#define TIMER_ENABLE		0x08
#define TIMER_ENABLE_CLR_ON_MATCH_EN	BIT(1)
#define TIMER_ENABLE_EN			BIT(0)
#define TIMER_CLEAR		0x0c
#define GPT_HZ			32768
#define DGT_SHIFT		5
#define DGT_HZ			(19200000 >> DGT_SHIFT)

static void __iomem *gpt_base, *dgt_base;

static irqreturn_t msm7x00_timer_interrupt(int irq, void *dev_id)
{
	struct clock_event_device *evt = dev_id;

	hero_crumb_tick();
	if (clockevent_state_oneshot(evt)) {
		u32 ctrl = readl_relaxed(gpt_base + TIMER_ENABLE);

		writel_relaxed(ctrl & ~TIMER_ENABLE_EN, gpt_base + TIMER_ENABLE);
	}
	evt->event_handler(evt);
	return IRQ_HANDLED;
}

static int msm7x00_set_next_event(unsigned long cycles, struct clock_event_device *evt)
{
	u32 ctrl = readl_relaxed(gpt_base + TIMER_ENABLE);

	writel_relaxed(0, gpt_base + TIMER_CLEAR);
	writel_relaxed(cycles, gpt_base + TIMER_MATCH_VAL);
	writel_relaxed(ctrl | TIMER_ENABLE_EN, gpt_base + TIMER_ENABLE);
	return 0;
}

static int msm7x00_shutdown(struct clock_event_device *evt)
{
	u32 ctrl = readl_relaxed(gpt_base + TIMER_ENABLE);

	writel_relaxed(ctrl & ~(TIMER_ENABLE_EN | TIMER_ENABLE_CLR_ON_MATCH_EN), gpt_base + TIMER_ENABLE);
	return 0;
}

static struct clock_event_device msm7x00_clockevent = {
	.name			= "gp_timer",
	.features		= CLOCK_EVT_FEAT_ONESHOT,
	.rating			= 200,
	.set_next_event		= msm7x00_set_next_event,
	.set_state_shutdown	= msm7x00_shutdown,
	.set_state_oneshot	= msm7x00_shutdown,	/* enabled in set_next_event */
	.tick_resume		= msm7x00_shutdown,
};

/* a single COUNT read can be torn (L6 t9, with SD PIO traffic): read until two reads agree */
static u32 notrace dgt_count(void)
{
	u32 a = readl_relaxed(dgt_base + TIMER_COUNT_VAL), b;
	int i;

	for (i = 0; i < 8; i++) {
		b = readl_relaxed(dgt_base + TIMER_COUNT_VAL);
		if (b - a < 0x1000)
			return b;
		a = b;
	}
	return b;
}

static u64 notrace msm7x00_dgt_read(struct clocksource *cs)
{
	return dgt_count() >> DGT_SHIFT;
}

static struct clocksource msm7x00_clocksource = {
	.name	= "dg_timer",
	.rating	= 300,
	.read	= msm7x00_dgt_read,
	.mask	= CLOCKSOURCE_MASK(32 - DGT_SHIFT),
	.flags	= CLOCK_SOURCE_IS_CONTINUOUS,
};

static u64 notrace msm7x00_sched_clock_read(void)
{
	return dgt_count() >> DGT_SHIFT;
}

static int __init msm7x00_timer_init(struct device_node *np)
{
	struct clock_event_device *ce = &msm7x00_clockevent;
	void __iomem *base;
	int irq, ret;

	base = of_iomap(np, 0);
	if (!base)
		return -ENOMEM;
	gpt_base = base;		/* CSR + 0x00 */
	dgt_base = base + 0x10;		/* CSR + 0x10 */
	irq = irq_of_parse_and_map(np, 0);	/* GPT match (7) */
	if (!irq) {
		struct of_phandle_args oa;
		int r = of_irq_parse_one(np, 0, &oa);

		pr_err("msm7x00-timer: no irq: parse %d np %pOF n %d args %u %u; domain %p\n", r,
		       r ? NULL : oa.np, r ? -1 : oa.args_count, r ? 0 : oa.args[0], r ? 0 : oa.args[1],
		       r ? NULL : irq_find_host(oa.np));
		return -EINVAL;
	}

	writel_relaxed(0, gpt_base + TIMER_ENABLE);
	writel_relaxed(0, gpt_base + TIMER_CLEAR);
	writel_relaxed(~0, gpt_base + TIMER_MATCH_VAL);
	ce->cpumask = cpumask_of(0);
	ce->irq = irq;
	ret = request_irq(irq, msm7x00_timer_interrupt, IRQF_TIMER | IRQF_NOBALANCING,
			  ce->name, ce);
	if (ret) {
		pr_err("msm7x00-timer: request_irq %d: %d\n", irq, ret);
		return ret;
	}
	clockevents_config_and_register(ce, GPT_HZ, 4, 0xffffffff);

	writel_relaxed(TIMER_ENABLE_EN, dgt_base + TIMER_ENABLE);	/* the watchdog may have done it already */
	ret = clocksource_register_hz(&msm7x00_clocksource, DGT_HZ);
	if (ret)
		pr_err("msm7x00-timer: clocksource: %d\n", ret);
	sched_clock_register(msm7x00_sched_clock_read, 32 - DGT_SHIFT, DGT_HZ);
	pr_info("msm7x00-timer: GPT %d Hz irq %d, DGT %d Hz\n", GPT_HZ, irq, DGT_HZ);
	return 0;
}
TIMER_OF_DECLARE(msm7x00_timer, "qcom,msm7x00-timer", msm7x00_timer_init);
