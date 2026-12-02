/* drivers/input/misc/hero_nav.c
 *
 * HTC Hero trackball ("hero-nav") for 3.4, M8 8d.
 *
 * The trackball has four direction lines (GPIO 94 up, 83 down, 39 left, 37 right on this board, M8 8a).
 * Each line toggles once per step of the ball in its direction. The vendor 2.6.35 drove them through
 * Android's gpio_event axis code (not in mainline) with a map that, at its default threshold 1, turns
 * every toggle into one REL step: left -> X-1, right -> X+1, up -> Y-1, down -> Y+1. This driver does
 * exactly that and nothing more:
 *  - one IRQ per line, both edges (2.6.35's trigger for these pins; msmgpio emulates both edges by
 *    flipping the polarity), always passed explicitly;
 *  - glitch filter: a toggle counts only when the line's level differs from the last accepted level,
 *    so an edge pair faster than the IRQ (a bounce) counts as nothing;
 *  - storm guard: more than 100 interrupts on one line within one 10 ms tick disables that line for
 *    500 ms (rate-limited log), so a stuck or ringing line can never live-lock the CPU (M4 d5 SD
 *    card-detect storm);
 *  - toggles within settle_ms of power-on are ignored (vendor nav_just_on: 1-2 jiffies);
 *  - JOGBALL_EN (GPIO 98) is driven high at probe, as gpio_event's power(1) did on 2.6.35.
 * The press is not here: it is a key-matrix position (column 33 / row 40), reported as BTN_MOUSE by
 * the matrix keypad (board-hero-keypad.c).
 *
 * GPL v2.
 */
#include <linux/module.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ratelimit.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/input/hero_nav.h>

#define NAV_STORM_PER_TICK	100
#define NAV_STORM_OFF_MS	500

struct hero_nav;
struct nav_line {
	struct hero_nav *nav;
	int idx, gpio, irq, level;
	unsigned long tick;
	unsigned int tick_count;
	unsigned long steps, glitches, storms;
	struct delayed_work reenable;
};

struct hero_nav {
	struct input_dev *input;
	const struct hero_nav_platform_data *pdata;
	unsigned long settle_until;
	struct nav_line line[HERO_NAV_LINES];
};

static const char * const nav_names[HERO_NAV_LINES] = { "nav-up", "nav-down", "nav-left", "nav-right" };

static void nav_reenable(struct work_struct *work)
{
	struct nav_line *l = container_of(work, struct nav_line, reenable.work);

	l->level = gpio_get_value(l->gpio);
	l->tick_count = 0;
	enable_irq(l->irq);
}

static irqreturn_t nav_irq(int irq, void *dev_id)
{
	struct nav_line *l = dev_id;
	struct hero_nav *nav = l->nav;
	int level = gpio_get_value(l->gpio);

	if (l->tick != jiffies) {
		l->tick = jiffies;
		l->tick_count = 0;
	}
	if (++l->tick_count > NAV_STORM_PER_TICK) {
		l->storms++;
		disable_irq_nosync(irq);
		schedule_delayed_work(&l->reenable, msecs_to_jiffies(NAV_STORM_OFF_MS));
		pr_warn_ratelimited("hero-nav: %s interrupt storm, line off for %d ms\n",
				    nav_names[l->idx], NAV_STORM_OFF_MS);
		return IRQ_HANDLED;
	}
	if (level == l->level) {	/* no net change since the last accepted toggle */
		l->glitches++;
		return IRQ_HANDLED;
	}
	l->level = level;
	if (time_before(jiffies, nav->settle_until))
		return IRQ_HANDLED;
	l->steps++;
	switch (l->idx) {
	case HERO_NAV_UP:	input_report_rel(nav->input, REL_Y, -1); break;
	case HERO_NAV_DOWN:	input_report_rel(nav->input, REL_Y, 1); break;
	case HERO_NAV_LEFT:	input_report_rel(nav->input, REL_X, -1); break;
	case HERO_NAV_RIGHT:	input_report_rel(nav->input, REL_X, 1); break;
	}
	input_sync(nav->input);
	return IRQ_HANDLED;
}

static ssize_t nav_stats_show(struct device *dev, struct device_attribute *attr, char *b)
{
	struct hero_nav *nav = platform_get_drvdata(to_platform_device(dev));
	int i, n = 0;

	for (i = 0; i < HERO_NAV_LINES; i++)
		n += sprintf(b + n, "%s gpio %d level %d steps %lu glitches %lu storms %lu\n",
			     nav_names[i], nav->line[i].gpio, gpio_get_value(nav->line[i].gpio),
			     nav->line[i].steps, nav->line[i].glitches, nav->line[i].storms);
	return n;
}
static DEVICE_ATTR(stats, 0444, nav_stats_show, NULL);

static int hero_nav_probe(struct platform_device *pdev)
{
	const struct hero_nav_platform_data *pd = pdev->dev.platform_data;
	struct hero_nav *nav;
	struct input_dev *in;
	int i, ret;

	if (!pd)
		return -EINVAL;
	nav = kzalloc(sizeof(*nav), GFP_KERNEL);
	in = input_allocate_device();
	if (!nav || !in) {
		ret = -ENOMEM;
		goto err_alloc;
	}
	nav->pdata = pd;
	nav->input = in;
	in->name = "hero-nav";
	in->phys = "hero-nav/input0";
	in->dev.parent = &pdev->dev;
	in->id.bustype = BUS_HOST;
	input_set_capability(in, EV_REL, REL_X);
	input_set_capability(in, EV_REL, REL_Y);
	/* M11: Android EventHub (2.3) classes a device as a trackball only if it also has BTN_MOUSE; the press
	 * itself stays a key-matrix position (matrix-keypad reports BTN_MOUSE), so this key is never sent here. */
	input_set_capability(in, EV_KEY, BTN_MOUSE);
	platform_set_drvdata(pdev, nav);

	ret = gpio_request_one(pd->gpio_enable, GPIOF_OUT_INIT_HIGH, "jogball_en");
	if (ret)
		goto err_alloc;
	nav->settle_until = jiffies + msecs_to_jiffies(pd->settle_ms) + 1;

	ret = input_register_device(in);
	if (ret)
		goto err_en;

	for (i = 0; i < HERO_NAV_LINES; i++) {
		struct nav_line *l = &nav->line[i];

		l->nav = nav;
		l->idx = i;
		l->gpio = pd->gpio[i];
		INIT_DELAYED_WORK(&l->reenable, nav_reenable);
		ret = gpio_request_one(l->gpio, GPIOF_IN, nav_names[i]);
		if (ret)
			goto err_lines;
		l->level = gpio_get_value(l->gpio);
		l->irq = gpio_to_irq(l->gpio);
		ret = request_irq(l->irq, nav_irq, IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				  nav_names[i], l);
		if (ret) {
			gpio_free(l->gpio);
			goto err_lines;
		}
	}
	device_create_file(&pdev->dev, &dev_attr_stats);
	dev_info(&pdev->dev, "hero-nav: up %d down %d left %d right %d (both edges), enable %d\n",
		 pd->gpio[0], pd->gpio[1], pd->gpio[2], pd->gpio[3], pd->gpio_enable);
	return 0;

err_lines:
	while (--i >= 0) {
		free_irq(nav->line[i].irq, &nav->line[i]);
		cancel_delayed_work_sync(&nav->line[i].reenable);
		gpio_free(nav->line[i].gpio);
	}
	input_unregister_device(in);
	in = NULL;
err_en:
	gpio_set_value(pd->gpio_enable, 0);
	gpio_free(pd->gpio_enable);
err_alloc:
	input_free_device(in);
	kfree(nav);
	return ret;
}

static void hero_nav_remove(struct platform_device *pdev)
{
	struct hero_nav *nav = platform_get_drvdata(pdev);
	int i;

	device_remove_file(&pdev->dev, &dev_attr_stats);
	for (i = 0; i < HERO_NAV_LINES; i++) {
		free_irq(nav->line[i].irq, &nav->line[i]);
		cancel_delayed_work_sync(&nav->line[i].reenable);
		gpio_free(nav->line[i].gpio);
	}
	input_unregister_device(nav->input);
	gpio_set_value(nav->pdata->gpio_enable, 0);
	gpio_free(nav->pdata->gpio_enable);
	kfree(nav);
}

static struct platform_driver hero_nav_driver = {
	.probe	= hero_nav_probe,
	.remove	= hero_nav_remove,
	.driver	= { .name = "hero-nav", .owner = THIS_MODULE },
};
module_platform_driver(hero_nav_driver);

MODULE_DESCRIPTION("HTC Hero trackball (direction-line toggle counter)");
MODULE_LICENSE("GPL");
