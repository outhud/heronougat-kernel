// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x00A regulators over proc_comm (the PMIC belongs to the modem).
 *
 * Source: 3.4 arch/arm/mach-msm/vreg.c (VREG_SWITCH id/enable, VREG_SET_LEVEL id/mV, 7x00 id table),
 *         port-3.4/board-hero-mmc.c (gp6 = SD slot, 2850 mV).
 * Why:    deferred from L3; the SD slot (L6) is the first consumer. proc_comm cannot read a vreg back,
 *         so enable state is tracked here (is_enabled = what we last asked for). One DT child per
 *         vreg: qcom,vreg-id + regulator-min/max-microvolt. Fixed-voltage regulators (n_voltages 1, the
 *         MMC core derives the OCR mask from them); the level is sent to the modem on enable, normally
 *         the nominal voltage, or qcom,pcom-mv where the rail's level differs from what the consumer's
 *         OCR must see (WL1251: its SDIO OCR quirk claims 1.8 V I/O, the "wlan" rail runs at 3.0 V).
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regulator/machine.h>
#include <linux/slab.h>
#include "pcom.h"

struct pvreg {
	struct regulator_desc desc;
	unsigned int id, mv;
	int on;
};

static int pvreg_switch(struct regulator_dev *rdev, int on)
{
	struct pvreg *v = rdev_get_drvdata(rdev);
	unsigned int id = v->id, en = on, mv = v->mv;
	int rc = 0;

	if (on && mv)
		rc = msm_proc_comm(PCOM_VREG_SET_LEVEL, &id, &mv);
	id = v->id;
	if (!rc)
		rc = msm_proc_comm(PCOM_VREG_SWITCH, &id, &en);
	if (!rc)
		v->on = on;
	return rc;
}

static int pvreg_enable(struct regulator_dev *rdev)
{
	return pvreg_switch(rdev, 1);
}

static int pvreg_disable(struct regulator_dev *rdev)
{
	return pvreg_switch(rdev, 0);
}

static int pvreg_is_enabled(struct regulator_dev *rdev)
{
	return ((struct pvreg *)rdev_get_drvdata(rdev))->on;
}

static const struct regulator_ops pvreg_ops = {
	.enable		= pvreg_enable,
	.disable	= pvreg_disable,
	.is_enabled	= pvreg_is_enabled,
	.list_voltage	= regulator_list_voltage_linear,
};

static int pvreg_probe(struct platform_device *pdev)
{
	struct device_node *np;
	int n = 0;

	for_each_child_of_node(pdev->dev.of_node, np) {
		struct regulator_config cfg = { };
		struct regulator_dev *rdev;
		struct pvreg *v = devm_kzalloc(&pdev->dev, sizeof(*v), GFP_KERNEL);

		if (!v || of_property_read_u32(np, "qcom,vreg-id", &v->id)) {
			of_node_put(np);
			return -EINVAL;
		}
		v->desc.name = np->name;
		v->desc.of_match = np->name;
		v->desc.type = REGULATOR_VOLTAGE;
		v->desc.owner = THIS_MODULE;
		v->desc.ops = &pvreg_ops;
		cfg.dev = &pdev->dev;
		cfg.of_node = np;
		cfg.driver_data = v;
		cfg.init_data = of_get_regulator_init_data(&pdev->dev, np, &v->desc);
		if (!cfg.init_data || !cfg.init_data->constraints.min_uV) {
			of_node_put(np);
			return -EINVAL;
		}
		v->desc.n_voltages = 1;
		v->desc.min_uV = cfg.init_data->constraints.min_uV;
		v->desc.fixed_uV = v->desc.min_uV;
		v->mv = v->desc.min_uV / 1000;
		of_property_read_u32(np, "qcom,pcom-mv", &v->mv);
		rdev = devm_regulator_register(&pdev->dev, &v->desc, &cfg);
		if (IS_ERR(rdev)) {
			of_node_put(np);
			return PTR_ERR(rdev);
		}
		n++;
	}
	dev_info(&pdev->dev, "%d proc_comm vregs\n", n);
	return 0;
}

static const struct of_device_id pvreg_of[] = {
	{ .compatible = "qcom,msm7x00-pcom-vregs" },
	{ }
};

static struct platform_driver pvreg_driver = {
	.probe = pvreg_probe,
	.driver = { .name = "msm7x00-pcom-vreg", .of_match_table = pvreg_of },
};
static int __init pvreg_init(void)
{
	return platform_driver_register(&pvreg_driver);
}
subsys_initcall(pvreg_init);
