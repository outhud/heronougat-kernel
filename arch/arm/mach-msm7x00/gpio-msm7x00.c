// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x00A GPIO banks 0-5 (GPIO 0-121), registers accessed directly.
 *
 * Source: 3.4 drivers/gpio/gpio-msm-v1.c (msm_gpio_chips_msm7x01: OUT/OE/IN shadow registers at
 *         GPIO1+0x800 and GPIO2+0xC00), reference state docs/baseline-3.4/capture/c4/capture/registers.txt.
 * Why:    no 6.x driver. Bank 5 (107-121) added in L7 (touch power; 3.4's M8 used it). GPIO 25 is PS_HOLD (the
 *         restart chain drives it raw): it is a reserved line (DT gpio-reserved-ranges), never handed out.
 *         Reading a bank base (0xa9200000) is an imprecise abort: only +0x800/+0xc00 offsets are used.
 *         hero_gpio.l3check=1: L3 readback (bank registers, then keypad columns 33-35 as outputs low).
 *         Interrupts (L6): per-bank EDGE/POS/EN/CLEAR/STATUS, chained from VIC 32 (GPIO1 banks) and
 *         33 (GPIO2 bank 1); both-edge emulated by flipping POS to the opposite level (3.4, bounded).
 */
#include <linux/gpio/driver.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/machine.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/interrupt.h>

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "hero_gpio."
static int l3check;
module_param(l3check, int, 0444);

struct bank { u16 first, n; u8 g2; u16 out, oe, in, edge, pos, en, clr, st; };
static const struct bank banks[] = {
	/*  first  n  g2   out   oe    in    edge  pos   en    clear status */
	{   0, 16, 0, 0x00, 0x10, 0x34, 0x60, 0x70, 0x80, 0x90, 0xa0 },
	{  16, 27, 1, 0x00, 0x08, 0x20, 0x50, 0x58, 0x60, 0x68, 0x70 },
	{  43, 25, 0, 0x04, 0x14, 0x38, 0x64, 0x74, 0x84, 0x94, 0xa4 },
	{  68, 27, 0, 0x08, 0x18, 0x3c, 0x68, 0x78, 0x88, 0x98, 0xa8 },
	{  95, 12, 0, 0x0c, 0x1c, 0x40, 0x6c, 0x7c, 0x8c, 0x9c, 0xac },
	/* bank 5: touch power/level shift 108/109 (M8 drove them on 3.4) */
	{ 107, 15, 0, 0x50, 0x54, 0x44, 0xc0, 0xbc, 0xb8, 0xb4, 0xb0 },
};
#define NGPIO 122

static void __iomem *sh[2];	/* GPIO1 + 0x800, GPIO2 + 0xc00 */
static DEFINE_RAW_SPINLOCK(lock);

static const struct bank *bank_of(unsigned int g, u32 *bit)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(banks); i++)
		if (g >= banks[i].first && g < banks[i].first + banks[i].n) {
			*bit = 1u << (g - banks[i].first);
			return &banks[i];
		}
	return NULL;
}

static void rmw(void __iomem *r, u32 bit, int set)
{
	u32 v = readl(r);

	writel(set ? v | bit : v & ~bit, r);
}

static int g_get(struct gpio_chip *gc, unsigned int g)
{
	u32 bit;
	const struct bank *b = bank_of(g, &bit);

	return !!(readl(sh[b->g2] + b->in) & bit);
}

static int g_set(struct gpio_chip *gc, unsigned int g, int v)
{
	u32 bit;
	const struct bank *b = bank_of(g, &bit);
	unsigned long f;

	raw_spin_lock_irqsave(&lock, f);
	rmw(sh[b->g2] + b->out, bit, v);
	raw_spin_unlock_irqrestore(&lock, f);
	return 0;
}

static int g_dir_in(struct gpio_chip *gc, unsigned int g)
{
	u32 bit;
	const struct bank *b = bank_of(g, &bit);
	unsigned long f;

	raw_spin_lock_irqsave(&lock, f);
	rmw(sh[b->g2] + b->oe, bit, 0);
	raw_spin_unlock_irqrestore(&lock, f);
	return 0;
}

static int g_dir_out(struct gpio_chip *gc, unsigned int g, int v)
{
	u32 bit;
	const struct bank *b = bank_of(g, &bit);
	unsigned long f;

	raw_spin_lock_irqsave(&lock, f);
	rmw(sh[b->g2] + b->out, bit, v);
	rmw(sh[b->g2] + b->oe, bit, 1);
	raw_spin_unlock_irqrestore(&lock, f);
	return 0;
}

static int g_get_dir(struct gpio_chip *gc, unsigned int g)
{
	u32 bit;
	const struct bank *b = bank_of(g, &bit);

	return readl(sh[b->g2] + b->oe) & bit ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static struct gpio_chip chip = {
	.label		= "msm7x00-gpio",
	.base		= 0,	/* legacy numbers = vendor GPIO numbers for the 3.4 board drivers (deprecated API) */
	.ngpio		= NGPIO,
	.get		= g_get,
	.set		= g_set,
	.direction_input = g_dir_in,
	.direction_output = g_dir_out,
	.get_direction	= g_get_dir,
	.owner		= THIS_MODULE,
};


/* ---- interrupts ---- */
static u32 both_edge[ARRAY_SIZE(banks)];

static void update_both_edge(const struct bank *b, unsigned int i)
{
	int loop = 100;
	u32 val, val2, pol, st;

	if (!both_edge[i])
		return;
	do {
		val = readl(sh[b->g2] + b->in);
		pol = (readl(sh[b->g2] + b->pos) & ~both_edge[i]) | (~val & both_edge[i]);
		writel(pol, sh[b->g2] + b->pos);
		st = readl(sh[b->g2] + b->st);
		val2 = readl(sh[b->g2] + b->in);
		if (((val ^ val2) & both_edge[i] & ~st) == 0)
			return;
	} while (loop-- > 0);
	pr_err_ratelimited("msm7x00-gpio: both-edge did not settle (bank %u)\n", i);
}

static void g_irq_ack(struct irq_data *d)
{
	u32 bit;
	const struct bank *b = bank_of(irqd_to_hwirq(d), &bit);
	unsigned long f;

	raw_spin_lock_irqsave(&lock, f);
	writel(bit, sh[b->g2] + b->clr);
	update_both_edge(b, b - banks);
	raw_spin_unlock_irqrestore(&lock, f);
}

static void g_irq_mask(struct irq_data *d)
{
	u32 bit;
	const struct bank *b = bank_of(irqd_to_hwirq(d), &bit);
	unsigned long f;

	raw_spin_lock_irqsave(&lock, f);
	rmw(sh[b->g2] + b->en, bit, 0);
	raw_spin_unlock_irqrestore(&lock, f);
	gpiochip_disable_irq(&chip, irqd_to_hwirq(d));
}

static void g_irq_unmask(struct irq_data *d)
{
	u32 bit;
	const struct bank *b = bank_of(irqd_to_hwirq(d), &bit);
	unsigned long f;

	gpiochip_enable_irq(&chip, irqd_to_hwirq(d));
	raw_spin_lock_irqsave(&lock, f);
	rmw(sh[b->g2] + b->en, bit, 1);
	raw_spin_unlock_irqrestore(&lock, f);
}

static int g_irq_set_type(struct irq_data *d, unsigned int type)
{
	u32 bit;
	const struct bank *b = bank_of(irqd_to_hwirq(d), &bit);
	unsigned int i = b - banks;
	unsigned long f;

	raw_spin_lock_irqsave(&lock, f);
	if (type & IRQ_TYPE_EDGE_BOTH) {
		rmw(sh[b->g2] + b->edge, bit, 1);
		irq_set_handler_locked(d, handle_edge_irq);
	} else {
		rmw(sh[b->g2] + b->edge, bit, 0);
		irq_set_handler_locked(d, handle_level_irq);
	}
	if ((type & IRQ_TYPE_EDGE_BOTH) == IRQ_TYPE_EDGE_BOTH) {
		both_edge[i] |= bit;
		update_both_edge(b, i);
	} else {
		both_edge[i] &= ~bit;
		rmw(sh[b->g2] + b->pos, bit, !!(type & (IRQ_TYPE_EDGE_RISING | IRQ_TYPE_LEVEL_HIGH)));
	}
	raw_spin_unlock_irqrestore(&lock, f);
	return 0;
}

static const struct irq_chip g_irq_chip = {
	.name		= "msm7x00-gpio",
	.irq_ack	= g_irq_ack,
	.irq_mask	= g_irq_mask,
	.irq_unmask	= g_irq_unmask,
	.irq_set_type	= g_irq_set_type,
	.flags		= IRQCHIP_IMMUTABLE | IRQCHIP_SKIP_SET_WAKE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static void g_irq_handler(struct irq_desc *desc)
{
	struct irq_chip *pc = irq_desc_get_chip(desc);
	unsigned int i;

	chained_irq_enter(pc, desc);
	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		const struct bank *b = &banks[i];
		u32 st = readl(sh[b->g2] + b->st) & readl(sh[b->g2] + b->en);

		while (st) {
			unsigned int j = __ffs(st);

			st &= ~BIT(j);
			generic_handle_domain_irq(chip.irq.domain, b->first + j);
		}
	}
	chained_irq_exit(pc, desc);
}

static void l3_dump(const char *when)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		const struct bank *b = &banks[i];

		pr_info("hero-l3 gpio %s bank%u (%u-%u) GPIO%u +%05x OUT=%08x +%05x OE=%08x +%05x IN=%08x\n",
			when, i, b->first, b->first + b->n - 1, b->g2 + 1, b->out, readl(sh[b->g2] + b->out),
			b->oe, readl(sh[b->g2] + b->oe), b->in, readl(sh[b->g2] + b->in));
	}
}

static int msm7x00_gpio_probe(struct platform_device *pdev)
{
	void __iomem *g1 = devm_platform_ioremap_resource(pdev, 0);
	void __iomem *g2 = devm_platform_ioremap_resource(pdev, 1);
	int ret;

	if (IS_ERR(g1) || IS_ERR(g2))
		return -ENOMEM;
	sh[0] = g1 + 0x800;
	sh[1] = g2 + 0xc00;
	chip.parent = &pdev->dev;
	{
		struct gpio_irq_chip *girq = &chip.irq;
		int p0 = platform_get_irq(pdev, 0), p1 = platform_get_irq(pdev, 1);
		unsigned int i;

		if (p0 > 0 && p1 > 0) {
			static unsigned int parents[2];

			/* nothing enabled or pending before a consumer asks (HBOOT's state is unknown) */
			for (i = 0; i < ARRAY_SIZE(banks); i++) {
				writel(0, sh[banks[i].g2] + banks[i].en);
				writel(~0u, sh[banks[i].g2] + banks[i].clr);
			}
			parents[0] = p0;
			parents[1] = p1;
			gpio_irq_chip_set_chip(girq, &g_irq_chip);
			girq->parent_handler = g_irq_handler;
			girq->num_parents = 2;
			girq->parents = parents;
			girq->default_type = IRQ_TYPE_NONE;
			girq->handler = handle_bad_irq;
		}
	}
	ret = devm_gpiochip_add_data(&pdev->dev, &chip, NULL);
	if (ret)
		return ret;
	dev_info(&pdev->dev, "GPIO 0-%d (banks 0-5)\n", NGPIO - 1);
	if (l3check) {
		static const unsigned int cols[] = { 33, 34, 35 };	/* keypad columns: out lo in 3.4 */
		unsigned int i;

		l3_dump("boot");
		for (i = 0; i < ARRAY_SIZE(cols); i++) {
			struct gpio_desc *d = gpiochip_request_own_desc(&chip, cols[i], "l3-kbd-col",
								GPIO_ACTIVE_HIGH, GPIOD_OUT_LOW);
			pr_info("hero-l3 gpio set %u out lo: %s dir=%s val=%d\n", cols[i],
				IS_ERR(d) ? "FAILED" : "ok", g_get_dir(&chip, cols[i]) ? "in" : "out",
				g_get(&chip, cols[i]));
		}
		l3_dump("after");
	}
	return 0;
}

static const struct of_device_id msm7x00_gpio_of[] = {
	{ .compatible = "qcom,msm7x00-gpio" },
	{ }
};

static struct platform_driver msm7x00_gpio_driver = {
	.probe = msm7x00_gpio_probe,
	.driver = { .name = "msm7x00-gpio", .of_match_table = msm7x00_gpio_of },
};
static int __init msm7x00_gpio_init(void)
{
	return platform_driver_register(&msm7x00_gpio_driver);
}
postcore_initcall(msm7x00_gpio_init);
