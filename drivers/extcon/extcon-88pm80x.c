// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cable detection of the Marvell 88PM80x PMICs
 *
 * The PMIC only knows whether a cable supplies 5 V, not what kind it is. This
 * is reported as EXTCON_USB, also for a charger.
 */

#include <linux/err.h>
#include <linux/extcon-provider.h>
#include <linux/interrupt.h>
#include <linux/mfd/88pm80x.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>

struct pm80x_vbus {
	struct regmap *map;
	struct extcon_dev *edev;
};

static const unsigned int pm80x_vbus_cables[] = {
	EXTCON_USB,
	EXTCON_NONE,
};

static int pm80x_vbus_update(struct pm80x_vbus *vbus)
{
	unsigned int val;

	/* If in doubt there is a cable, as USB does not work without it */
	if (regmap_read(vbus->map, PM800_STATUS_1, &val))
		val = PM800_CHG_STS1;

	return extcon_set_state_sync(vbus->edev, EXTCON_USB,
				     val & PM800_CHG_STS1);
}

static irqreturn_t pm80x_vbus_irq(int irq, void *data)
{
	pm80x_vbus_update(data);

	return IRQ_HANDLED;
}

static int pm80x_vbus_probe(struct platform_device *pdev)
{
	struct pm80x_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct pm80x_vbus *vbus;
	int irq, ret;

	vbus = devm_kzalloc(dev, sizeof(*vbus), GFP_KERNEL);
	if (!vbus)
		return -ENOMEM;

	vbus->map = chip->regmap;
	platform_set_drvdata(pdev, vbus);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	vbus->edev = devm_extcon_dev_allocate(dev, pm80x_vbus_cables);
	if (IS_ERR(vbus->edev))
		return PTR_ERR(vbus->edev);

	ret = devm_extcon_dev_register(dev, vbus->edev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register extcon\n");

	ret = devm_request_threaded_irq(dev, irq, NULL, pm80x_vbus_irq,
					IRQF_ONESHOT, "88pm80x-vbus", vbus);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	return pm80x_vbus_update(vbus);
}

static int pm80x_vbus_resume(struct device *dev)
{
	pm80x_vbus_update(dev_get_drvdata(dev));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pm80x_vbus_pm_ops, NULL, pm80x_vbus_resume);

static const struct of_device_id pm80x_vbus_of_match[] = {
	{ .compatible = "marvell,88pm80x-vbus" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm80x_vbus_of_match);

static struct platform_driver pm80x_vbus_driver = {
	.driver = {
		.name = "88pm80x-vbus",
		.of_match_table = pm80x_vbus_of_match,
		.pm = pm_sleep_ptr(&pm80x_vbus_pm_ops),
	},
	.probe = pm80x_vbus_probe,
};
module_platform_driver(pm80x_vbus_driver);

MODULE_DESCRIPTION("Marvell 88PM80x cable detection");
MODULE_LICENSE("GPL");
