// SPDX-License-Identifier: GPL-2.0
/*
 * HTC Hero (MSM7201A) glue for the ChipIdea HDRC: device mode, external ULPI PHY.
 *
 * Source: port-3.4/0010 ci13xxx_hero.c (= vendor 2.6.35 msm72k + board-hero.c bring-up): usb_hs_clk +
 *         usb_hs_pclk first, controller reset, PHY reset pulse on GPIO 100 (active low, 10 ms), and on
 *         every controller reset SBUSCFG = INCR4, PORTSC.PTS = ULPI, ULPI writes {0x40->0x31,
 *         0x01->0x0d, 0x01->0x10}; on stop the PHY goes non-driving (soft disconnect).
 * Why:    ci_hdrc_msm.c targets the later integrated PHYs (qcom,usb-hs-phy). No VBUS detection on the
 *         Hero bring-up (always on USB): CI_HDRC_FORCE_VBUS_ACTIVE_ALWAYS. A dummy usb_phy satisfies
 *         the core's PHY lookup; the glue does the PHY itself. Every ULPI wait is bounded.
 * VBUS (INT base-load hunt s6: the running ULPI PHY costs ~38 mA): the modem reports the cable
 *         (hero_battery M2A cable_update -> "usb"/"ac" power supplies online). With vbus_follow=1 the
 *         glue turns "no cable" into a gadget VBUS disconnect: the core stops the controller, drops its
 *         runtime-PM reference and, after the 2 s autosuspend, sets PORTSC.PHCD (the ULPI PHY suspends).
 *         lpm_clocks=1 also unprepares usb_hs_clk/pclk while in LPM (PCOM clocks only switch there).
 *         vbus_off=1 forces "no cable" for measurements with the cable in (adb drops until it is 0).
 *         Defaults (INT s13/s14, 2026-11-26): vbus_follow=1 and lpm_clocks=1. On battery the PHY and its
 *         clocks are off (~-80 mA vs the forced-VBUS mode), and a replug re-enumerates (with VBUS forced,
 *         the host never saw the phone again after an unplug); cable in, adb stays up (s10b). A missing
 *         cable report counts as cable in, so adb is never stranded. vbus_off stays a measurement knob.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>
#include <linux/usb/chipidea.h>
#include <linux/usb/phy.h>
#include <linux/usb/ulpi.h>
#include <linux/hero_crumb.h>
#include "bits.h"
#include "ci.h"

#define USB_USBCMD		0x0140
#define USB_USBINTR		0x0148
#define USB_ULPI_VIEWPORT	0x0170
#define USB_PORTSC		0x0184
#define USB_SBUSCFG		0x0090
#define ULPI_RUN		BIT(30)
#define ULPI_WRITE		BIT(29)
#define ULPI_ADDR(n)		(((n) & 255) << 16)
#define ULPI_DATA(n)		((n) & 255)

struct hero_ci {
	void __iomem *base;
	struct clk *core, *iface;
	struct gpio_desc *phy_rst;
	struct platform_device *ci;
	struct usb_phy phy;
	struct ci_hdrc_platform_data pdata;
	struct notifier_block psy_nb;
	struct work_struct vbus_work;
	struct mutex vbus_lock;
	bool vbus;			/* what the gadget was last told */
	bool clks_off;			/* lpm_clocks: usb_hs clocks unprepared in LPM */
};
static struct hero_ci *hci;

static bool vbus_follow = true;	/* follow the modem's cable report (s14: a replug re-enumerates) */
static bool vbus_off;		/* measurement: act as if the cable were out */
static bool lpm_clocks = true;	/* gate usb_hs_clk/pclk while the PHY is suspended (s13) */
module_param(lpm_clocks, bool, 0644);
MODULE_PARM_DESC(lpm_clocks, "unprepare the usb_hs clocks while in LPM");

static int hero_vbus_param_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret && hci)
		schedule_work(&hci->vbus_work);
	return ret;
}
static const struct kernel_param_ops hero_vbus_param_ops = {
	.set = hero_vbus_param_set, .get = param_get_bool,
};
module_param_cb(vbus_follow, &hero_vbus_param_ops, &vbus_follow, 0644);
MODULE_PARM_DESC(vbus_follow, "VBUS from the modem's cable report (usb/ac power supplies)");
module_param_cb(vbus_off, &hero_vbus_param_ops, &vbus_off, 0644);
MODULE_PARM_DESC(vbus_off, "force 'no cable' (measurement; adb drops)");

static bool hero_cable_in(void)
{
	static const char * const names[] = { "usb", "ac" };
	union power_supply_propval v;
	struct power_supply *psy;
	bool in = false;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			return true;	/* no report (yet): assume the cable, never strand adb */
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &v) && v.intval)
			in = true;
		power_supply_put(psy);
	}
	return in;
}

static void hero_vbus_work(struct work_struct *w)
{
	struct ci_hdrc *ci = platform_get_drvdata(hci->ci);
	bool want;

	if (!ci)
		return;
	want = !vbus_off && (!vbus_follow || hero_cable_in());
	mutex_lock(&hci->vbus_lock);
	if (want != hci->vbus) {
		pr_info("ci_hdrc_hero: VBUS %s (follow=%d off=%d)\n", want ? "on" : "off", vbus_follow, vbus_off);
		hci->vbus = want;
		if (want)
			usb_gadget_vbus_connect(&ci->gadget);
		else
			usb_gadget_vbus_disconnect(&ci->gadget);
	}
	mutex_unlock(&hci->vbus_lock);
}

static int hero_psy_notify(struct notifier_block *nb, unsigned long ev, void *data)
{
	struct power_supply *psy = data;

	/* atomic notifier chain: the gadget calls sleep, so defer */
	if (ev == PSY_EVENT_PROP_CHANGED && psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		schedule_work(&hci->vbus_work);
	return NOTIFY_OK;
}

/* PORTSC.PHCD (the core's enter_lpm), plus optionally the usb_hs clocks. Called by the core with
 * the controller IRQ disabled; on the way out the clocks come back before any register access. */
static void hero_enter_lpm(struct ci_hdrc *ci, bool enable)
{
	enum ci_hw_regs reg;
	u32 portsc, phcd;

	if (!enable && hci->clks_off) {
		if (clk_prepare_enable(hci->core) || clk_prepare_enable(hci->iface))
			pr_err("ci_hdrc_hero: usb_hs clocks did not come back\n");
		hci->clks_off = false;
	}
	/* as ci_hdrc_enter_lpm_common (static in core.c) */
	reg = ci->hw_bank.lpm ? OP_DEVLC : OP_PORTSC;
	phcd = PORTSC_PHCD(ci->hw_bank.lpm);
	portsc = hw_read(ci, reg, ~0);
	if (enable != !!(portsc & phcd))
		hw_write(ci, reg, phcd, enable ? phcd : 0);
	if (enable && lpm_clocks) {
		udelay(100);		/* let the PHY stop its clock before the link's goes */
		clk_disable_unprepare(hci->iface);
		clk_disable_unprepare(hci->core);
		hci->clks_off = true;
	}
	pr_info("ci_hdrc_hero: %s LPM (PORTSC 0x%08x, clocks %s)\n", enable ? "enter" : "leave",
		portsc, hci->clks_off ? "off" : "on");
}

static int hero_ulpi_write(u32 val, u32 reg)
{
	int us = 10000;

	writel(ULPI_RUN | ULPI_WRITE | ULPI_ADDR(reg) | ULPI_DATA(val), hci->base + USB_ULPI_VIEWPORT);
	while ((readl(hci->base + USB_ULPI_VIEWPORT) & ULPI_RUN) && --us)
		udelay(1);
	if (!us) {
		pr_err("ci_hdrc_hero: ULPI write 0x%02x -> 0x%02x timed out (viewport 0x%08x)\n",
		       val, reg, readl(hci->base + USB_ULPI_VIEWPORT));
		return -ETIMEDOUT;
	}
	return 0;
}

static int hero_ci_notify(struct ci_hdrc *ci, unsigned int event)
{
	static const u8 seq[] = { 0x40, 0x31, 0x01, 0x0d, 0x01, 0x10 };
	unsigned int i;

	switch (event) {
	case CI_HDRC_CONTROLLER_RESET_EVENT:
		writel(0x01, hci->base + USB_SBUSCFG);		/* INCR4 bursts (vendor 7x00A) */
		writel(0x80000000, hci->base + USB_PORTSC);	/* PTS = ULPI */
		for (i = 0; i < ARRAY_SIZE(seq); i += 2)
			if (hero_ulpi_write(seq[i], seq[i + 1]))
				return 0;
		hero_crumb_arg(HC_USB, 4);
		break;
	case CI_HDRC_CONTROLLER_STOPPED_EVENT:
		hero_ulpi_write(ULPI_FUNC_CTRL_OPMODE_MASK, ULPI_CLR(ULPI_FUNC_CTRL));
		hero_ulpi_write(ULPI_FUNC_CTRL_OPMODE_NONDRIVING, ULPI_SET(ULPI_FUNC_CTRL));
		break;
	}
	return 0;
}

static int hero_ci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	int ret;

	hci = devm_kzalloc(dev, sizeof(*hci), GFP_KERNEL);
	if (!hci)
		return -ENOMEM;
	hci->core = devm_clk_get(dev, "core");
	hci->iface = devm_clk_get(dev, "iface");
	if (IS_ERR(hci->core) || IS_ERR(hci->iface))
		return dev_err_probe(dev, -EPROBE_DEFER, "usb_hs clocks\n");
	/* clocks before any register access: an unclocked AHB slave can lock the bus */
	ret = clk_prepare_enable(hci->core);
	if (!ret)
		ret = clk_prepare_enable(hci->iface);
	if (ret)
		return ret;
	hero_crumb_arg(HC_USB, 1);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENXIO;
	/* no request_mem_region: the ci_hdrc core claims the same registers */
	hci->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!hci->base)
		return -ENOMEM;
	/* vendor order: interrupts off, controller into reset, then the PHY reset pulse */
	writel(0, hci->base + USB_USBINTR);
	writel(2, hci->base + USB_USBCMD);
	msleep(10);
	hci->phy_rst = devm_gpiod_get(dev, "phy-reset", GPIOD_OUT_HIGH);	/* asserted (active low) */
	if (IS_ERR(hci->phy_rst))
		return dev_err_probe(dev, PTR_ERR(hci->phy_rst), "phy-reset gpio\n");
	mdelay(10);
	gpiod_set_value(hci->phy_rst, 0);
	mdelay(10);
	hero_crumb_arg(HC_USB, 2);

	hci->phy.dev = dev;
	hci->phy.label = "hero-ulpi";
	hci->phy.type = USB_PHY_TYPE_USB2;
	hci->pdata.name = "ci_hdrc_hero";
	hci->pdata.capoffset = DEF_CAPOFFSET;
	hci->pdata.flags = CI_HDRC_DISABLE_STREAMING | CI_HDRC_FORCE_VBUS_ACTIVE_ALWAYS |
			   CI_HDRC_OVERRIDE_PHY_CONTROL | CI_HDRC_SUPPORTS_RUNTIME_PM;
	hci->pdata.enter_lpm = hero_enter_lpm;
	mutex_init(&hci->vbus_lock);
	INIT_WORK(&hci->vbus_work, hero_vbus_work);
	hci->vbus = true;		/* FORCE_VBUS_ACTIVE_ALWAYS: the core starts connected */
	hci->pdata.dr_mode = USB_DR_MODE_PERIPHERAL;
	hci->pdata.phy_mode = USBPHY_INTERFACE_MODE_ULPI;
	hci->pdata.usb_phy = &hci->phy;
	hci->pdata.notify_event = hero_ci_notify;
	hci->ci = ci_hdrc_add_device(dev, pdev->resource, pdev->num_resources, &hci->pdata);
	if (IS_ERR(hci->ci))
		return dev_err_probe(dev, PTR_ERR(hci->ci), "ci_hdrc_add_device\n");
	hero_crumb_arg(HC_USB, 3);
	hci->psy_nb.notifier_call = hero_psy_notify;
	ret = power_supply_reg_notifier(&hci->psy_nb);
	if (ret)
		dev_warn(dev, "power supply notifier: %d (vbus_follow inert)\n", ret);
	schedule_work(&hci->vbus_work);	/* vbus_follow/vbus_off from the cmdline */
	dev_info(dev, "ChipIdea HDRC (ULPI PHY) added\n");
	return 0;
}

static const struct of_device_id hero_ci_of[] = {
	{ .compatible = "qcom,msm7x00-hsusb" },
	{ }
};

static struct platform_driver hero_ci_driver = {
	.probe = hero_ci_probe,
	.driver = { .name = "ci_hdrc_hero", .of_match_table = hero_ci_of },
};
module_platform_driver(hero_ci_driver);
MODULE_LICENSE("GPL");
