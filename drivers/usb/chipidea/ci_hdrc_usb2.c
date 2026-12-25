// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2014 Marvell Technology Group Ltd.
 *
 * Antoine Tenart <antoine.tenart@free-electrons.com>
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/usb/chipidea.h>
#include <linux/usb/hcd.h>
#include <linux/usb/ulpi.h>

#include "ci.h"

struct ci_hdrc_usb2_priv {
	struct platform_device	*ci_pdev;
	struct clk		*clk;
	struct phy		*phy;
	bool			supports_runtime_pm;
};

static const struct ci_hdrc_platform_data ci_default_pdata = {
	.capoffset	= DEF_CAPOFFSET,
	.flags		= CI_HDRC_DISABLE_STREAMING,
};

static const struct ci_hdrc_platform_data ci_zynq_pdata = {
	.capoffset	= DEF_CAPOFFSET,
	.flags          = CI_HDRC_PHY_VBUS_CONTROL,
};

static const struct ci_hdrc_platform_data ci_zevio_pdata = {
	.capoffset	= DEF_CAPOFFSET,
	.flags		= CI_HDRC_REGS_SHARED | CI_HDRC_FORCE_FULLSPEED,
};

static const struct ci_hdrc_platform_data ci_pxa988_pdata = {
	.capoffset	= DEF_CAPOFFSET,
	.flags		= CI_HDRC_DISABLE_STREAMING |
			  CI_HDRC_REQUIRES_ALIGNED_DMA |
			  CI_HDRC_SUPPORTS_RUNTIME_PM |
			  CI_HDRC_FORCE_VBUS_ACTIVE_ALWAYS,
};

static const struct of_device_id ci_hdrc_usb2_of_match[] = {
	{ .compatible = "chipidea,usb2" },
	{ .compatible = "marvell,pxa988-usb", .data = &ci_pxa988_pdata },
	{ .compatible = "xlnx,zynq-usb-2.20a", .data = &ci_zynq_pdata },
	{ .compatible = "lsi,zevio-usb", .data = &ci_zevio_pdata },
	{ }
};
MODULE_DEVICE_TABLE(of, ci_hdrc_usb2_of_match);

static int ci_hdrc_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ci_hdrc_usb2_priv *priv;
	struct ci_hdrc_platform_data *ci_pdata = dev_get_platdata(dev);
	const struct ci_hdrc_platform_data *data;
	int ret;

	if (!ci_pdata) {
		ci_pdata = devm_kmalloc(dev, sizeof(*ci_pdata), GFP_KERNEL);
		if (!ci_pdata)
			return -ENOMEM;
		*ci_pdata = ci_default_pdata;	/* struct copy */
	}

	data = device_get_match_data(&pdev->dev);
	if (data)
		/* struct copy */
		*ci_pdata = *data;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(priv->clk))
		return PTR_ERR(priv->clk);

	ret = clk_prepare_enable(priv->clk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		return ret;
	}

	ci_pdata->name = dev_name(dev);
	priv->supports_runtime_pm = ci_pdata->flags & CI_HDRC_SUPPORTS_RUNTIME_PM;

	if (priv->supports_runtime_pm) {
		priv->phy = devm_phy_get(dev, "usb-phy");
		if (IS_ERR(priv->phy)) {
			ret = dev_err_probe(dev, PTR_ERR(priv->phy),
					    "failed to get the phy\n");
			goto clk_err;
		}
	}

	priv->ci_pdev = ci_hdrc_add_device(dev, pdev->resource,
					   pdev->num_resources, ci_pdata);
	if (IS_ERR(priv->ci_pdev)) {
		ret = PTR_ERR(priv->ci_pdev);
		if (ret != -EPROBE_DEFER)
			dev_err(dev,
				"failed to register ci_hdrc platform device: %d\n",
				ret);
		goto clk_err;
	}

	platform_set_drvdata(pdev, priv);

	if (priv->supports_runtime_pm)
		pm_runtime_set_active(dev);
	else
		pm_runtime_no_callbacks(dev);
	pm_runtime_enable(dev);

	return 0;

clk_err:
	clk_disable_unprepare(priv->clk);
	return ret;
}

static void ci_hdrc_usb2_remove(struct platform_device *pdev)
{
	struct ci_hdrc_usb2_priv *priv = platform_get_drvdata(pdev);

	if (priv->supports_runtime_pm)
		pm_runtime_get_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	ci_hdrc_remove_device(priv->ci_pdev);
	clk_disable_unprepare(priv->clk);
	if (priv->supports_runtime_pm) {
		pm_runtime_set_suspended(&pdev->dev);
		pm_runtime_put_noidle(&pdev->dev);
	}
}

/*
 * The controller is a child of this device, so it is in low power mode here.
 * It keeps its registers without the clock. The PHY is not needed to notice a
 * cable, extcon does that.
 */
static int ci_hdrc_usb2_runtime_suspend(struct device *dev)
{
	struct ci_hdrc_usb2_priv *priv = dev_get_drvdata(dev);

	phy_power_off(priv->phy);
	phy_exit(priv->phy);
	clk_disable_unprepare(priv->clk);

	return 0;
}

static int ci_hdrc_usb2_runtime_resume(struct device *dev)
{
	struct ci_hdrc_usb2_priv *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	ret = phy_init(priv->phy);
	if (ret)
		goto err_clk;

	ret = phy_power_on(priv->phy);
	if (ret)
		goto err_phy;

	return 0;

err_phy:
	phy_exit(priv->phy);
err_clk:
	clk_disable_unprepare(priv->clk);
	return ret;
}

static const struct dev_pm_ops ci_hdrc_usb2_pm_ops = {
	RUNTIME_PM_OPS(ci_hdrc_usb2_runtime_suspend,
		       ci_hdrc_usb2_runtime_resume, NULL)
};

static struct platform_driver ci_hdrc_usb2_driver = {
	.probe	= ci_hdrc_usb2_probe,
	.remove = ci_hdrc_usb2_remove,
	.driver	= {
		.name		= "chipidea-usb2",
		.of_match_table	= ci_hdrc_usb2_of_match,
		.pm		= pm_ptr(&ci_hdrc_usb2_pm_ops),
	},
};
module_platform_driver(ci_hdrc_usb2_driver);

MODULE_DESCRIPTION("ChipIdea HDRC USB2 binding for ci13xxx");
MODULE_AUTHOR("Antoine Tenart <antoine.tenart@free-electrons.com>");
MODULE_LICENSE("GPL");
