// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 DDR/AXI Devfreq Driver
 */

#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/devfreq.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>

struct pxa988_ddr_devfreq {
	struct devfreq_dev_profile profile;
	struct devfreq_passive_data passive_data;
	struct devfreq *devfreq;
	struct clk *clk;
};

static int pxa988_ddr_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct dev_pm_opp *opp;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	return dev_pm_opp_set_rate(dev, *freq);
}

static int pxa988_ddr_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct pxa988_ddr_devfreq *priv = dev_get_drvdata(dev);

	*freq = clk_get_rate(priv->clk);

	return 0;
}

static int pxa988_ddr_get_target_freq(struct devfreq *df, unsigned long *freq)
{
	unsigned int cpu_khz;

	/*
	 * governor_passive passes freqs->new (kHz) in *freq on CPUFREQ_POSTCHANGE,
	 * before cpufreq core updates policy->cur. When called with 0 (e.g. from
	 * min_freq/max_freq updates or initial registration), read policy->cur.
	 */
	cpu_khz = *freq ? (unsigned int)*freq : cpufreq_quick_get(0);

	/*
	 * Keep DDR at 312 MHz (VL0-capable) for CPU <= 1066 MHz so VCC_MAIN
	 * can drop to VL0/VL2; boost DDR to 533 MHz (VL3) at 1205 MHz CPU.
	 */
	*freq = (cpu_khz > 1066000) ? 533000000 : 312000000;

	return 0;
}

static int pxa988_ddr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pxa988_ddr_devfreq *priv;
	const char * const reg_names[] = { "vcc-main", NULL };
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get DDR clock\n");

	platform_set_drvdata(pdev, priv);

	if (of_property_present(dev->of_node, "vcc-main-supply")) {
		ret = devm_pm_opp_set_regulators(dev, reg_names);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to set vcc-main regulator\n");
	}

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add DDR OPP table\n");

	priv->profile.target = pxa988_ddr_target;
	priv->profile.get_cur_freq = pxa988_ddr_get_cur_freq;
	priv->profile.initial_freq = clk_get_rate(priv->clk);

	/* Register initial DDR voltage vote for the bootloader DDR rate. */
	ret = dev_pm_opp_set_rate(dev, priv->profile.initial_freq);
	if (ret)
		dev_warn(dev, "failed to set initial DDR OPP (%lu Hz): %d\n",
			 priv->profile.initial_freq, ret);

	priv->passive_data.parent_type = CPUFREQ_PARENT_DEV;
	priv->passive_data.get_target_freq = pxa988_ddr_get_target_freq;

	priv->devfreq = devm_devfreq_add_device(dev, &priv->profile,
						DEVFREQ_GOV_PASSIVE,
						&priv->passive_data);
	if (IS_ERR(priv->devfreq)) {
		/*
		 * The voltage vote goes away with this device. 533 MHz needs
		 * it, 312 MHz runs at the lowest voltage.
		 */
		dev_pm_opp_set_rate(dev, 312000000);
		return dev_err_probe(dev, PTR_ERR(priv->devfreq),
				     "failed to register DDR devfreq device\n");
	}

	return 0;
}

static const struct of_device_id pxa988_ddr_of_match[] = {
	{ .compatible = "marvell,pxa988-ddr" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa988_ddr_of_match);

static struct platform_driver pxa988_ddr_driver = {
	.probe = pxa988_ddr_probe,
	.driver = {
		.name = "pxa988-ddr-devfreq",
		.of_match_table = pxa988_ddr_of_match,
	},
};
module_platform_driver(pxa988_ddr_driver);

MODULE_DESCRIPTION("Marvell PXA988/PXA986 DDR/AXI Devfreq Driver");
MODULE_LICENSE("GPL");
