// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 APMU power domain driver
 *
 * Modeled on pxa1908-power-controller.c. Drives the hardware auto power
 * sequencer of the GPU (GC1000), VPU (Coda7542) and ISP islands.
 */

#include <linux/auxiliary_bus.h>
#include <linux/container_of.h>
#include <linux/dev_printk.h>
#include <linux/device.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#include <dt-bindings/power/marvell,pxa988-power.h>

/* VPU, GPU, ISP; shared by all islands, serialized by the regmap lock */
#define APMU_PWR_CTRL_REG	0xd8
#define APMU_PWR_BLK_TMR_REG	0xdc
#define APMU_PWR_STATUS_REG	0xf0

#define PWR_BLK_TMR_DEFAULT	0x20001fff

#define POWER_ON_LATENCY_US	300
#define POWER_OFF_LATENCY_US	20
#define POWER_POLL_TIMEOUT_US	(10 * USEC_PER_MSEC)
#define POWER_POLL_SLEEP_US	6

#define NR_DOMAINS		4

#define to_pxa988_pd(_genpd) container_of(_genpd, struct pxa988_pd, genpd)

struct pxa988_pd_ctrl {
	struct generic_pm_domain *domains[NR_DOMAINS];
	struct genpd_onecell_data onecell_data;
	struct regmap *base;
	struct device *dev;
};

struct pxa988_pd_data {
	u32 reg_clk_res_ctrl;
	u32 pwr_state;
	u32 hw_mode;
	bool keep_on;
};

struct pxa988_pd {
	const struct pxa988_pd_data data;
	struct pxa988_pd_ctrl *ctrl;
	struct generic_pm_domain genpd;
	bool initialized;
};

static inline bool pxa988_pd_is_on(struct pxa988_pd *pd)
{
	if (pd->data.keep_on)
		return true;

	return regmap_test_bits(pd->ctrl->base, APMU_PWR_STATUS_REG,
				pd->data.pwr_state);
}

static int pxa988_pd_power_on(struct generic_pm_domain *genpd)
{
	struct pxa988_pd *pd = to_pxa988_pd(genpd);
	const struct pxa988_pd_data *data = &pd->data;
	struct pxa988_pd_ctrl *ctrl = pd->ctrl;
	unsigned int status;
	int ret;

	regmap_set_bits(ctrl->base, data->reg_clk_res_ctrl, data->hw_mode);
	regmap_write(ctrl->base, APMU_PWR_BLK_TMR_REG, PWR_BLK_TMR_DEFAULT);
	regmap_set_bits(ctrl->base, APMU_PWR_CTRL_REG, data->pwr_state);

	ret = regmap_read_poll_timeout(ctrl->base, APMU_PWR_STATUS_REG, status,
				       status & data->pwr_state,
				       POWER_POLL_SLEEP_US,
				       POWER_ON_LATENCY_US + POWER_POLL_TIMEOUT_US);
	if (ret == -ETIMEDOUT)
		dev_err(ctrl->dev, "timed out powering on domain '%s'\n",
			pd->genpd.name);

	return ret;
}

static int pxa988_pd_power_off(struct generic_pm_domain *genpd)
{
	struct pxa988_pd *pd = to_pxa988_pd(genpd);
	const struct pxa988_pd_data *data = &pd->data;
	struct pxa988_pd_ctrl *ctrl = pd->ctrl;
	unsigned int status;
	int ret;

	regmap_clear_bits(ctrl->base, APMU_PWR_CTRL_REG, data->pwr_state);

	ret = regmap_read_poll_timeout(ctrl->base, APMU_PWR_STATUS_REG, status,
				       !(status & data->pwr_state),
				       POWER_POLL_SLEEP_US,
				       POWER_OFF_LATENCY_US + POWER_POLL_TIMEOUT_US);
	if (ret == -ETIMEDOUT) {
		dev_err(ctrl->dev, "timed out powering off domain '%s'\n",
			pd->genpd.name);
		return ret;
	}

	return regmap_clear_bits(ctrl->base, data->reg_clk_res_ctrl, data->hw_mode);
}

/* No separately switchable DSI island is known on PXA988; keep it a stub. */
static int pxa988_dsi_nop(struct generic_pm_domain *genpd)
{
	return 0;
}

#define DOMAIN(_id, _name, ctrl, mode, state) \
	[_id] = { \
		.data = { \
			.reg_clk_res_ctrl = ctrl, \
			.hw_mode = BIT(mode), \
			.pwr_state = BIT(state), \
		}, \
		.genpd = { \
			.name = _name, \
			.power_on = pxa988_pd_power_on, \
			.power_off = pxa988_pd_power_off, \
		}, \
	}

static struct pxa988_pd domains[NR_DOMAINS] = {
	DOMAIN(PXA988_POWER_DOMAIN_GPU, "gpu", 0xcc, 11, 0),
	DOMAIN(PXA988_POWER_DOMAIN_VPU, "vpu", 0xa4, 19, 2),
	DOMAIN(PXA988_POWER_DOMAIN_ISP, "isp", 0x38, 15, 4),
	[PXA988_POWER_DOMAIN_DSI] = {
		.genpd = {
			.name = "dsi",
			.power_on = pxa988_dsi_nop,
			.power_off = pxa988_dsi_nop,
			.flags = GENPD_FLAG_ALWAYS_ON,
		},
		.data = {
			.keep_on = true,
		},
	},
};

static void pxa988_pd_remove(struct auxiliary_device *auxdev)
{
	struct pxa988_pd *pd;
	int ret;

	of_genpd_del_provider(auxdev->dev.parent->of_node);

	for (int i = NR_DOMAINS - 1; i >= 0; i--) {
		pd = &domains[i];

		if (!pd->initialized)
			continue;

		if (!pd->data.keep_on && pxa988_pd_is_on(pd))
			pxa988_pd_power_off(&pd->genpd);

		ret = pm_genpd_remove(&pd->genpd);
		if (ret)
			dev_err(&auxdev->dev, "failed to remove domain '%s': %d\n",
				pd->genpd.name, ret);
		pd->initialized = false;
	}
}

static int pxa988_pd_init(struct pxa988_pd_ctrl *ctrl, int id, struct device *dev)
{
	struct pxa988_pd *pd = &domains[id];
	int ret;

	ctrl->domains[id] = &pd->genpd;
	pd->ctrl = ctrl;

	/* Sync hardware with the table: non-keep_on islands start off. */
	if (!pd->data.keep_on && pxa988_pd_is_on(pd)) {
		dev_warn(dev, "domain '%s' is on despite being default off; powering off\n",
			 pd->genpd.name);

		ret = pd->genpd.power_off(&pd->genpd);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to power off domain '%s'\n",
					     pd->genpd.name);
	}

	ret = pm_genpd_init(&pd->genpd, NULL, !pd->data.keep_on);
	if (ret)
		return dev_err_probe(dev, ret, "domain '%s' failed to initialize\n",
				     pd->genpd.name);

	pd->initialized = true;

	return 0;
}

static int pxa988_pd_probe(struct auxiliary_device *auxdev,
			   const struct auxiliary_device_id *aux_id)
{
	struct pxa988_pd_ctrl *ctrl;
	struct device *dev = &auxdev->dev;
	int ret;

	ctrl = devm_kzalloc(dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;

	auxiliary_set_drvdata(auxdev, ctrl);

	ctrl->base = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(ctrl->base))
		return dev_err_probe(dev, PTR_ERR(ctrl->base), "no regmap available\n");

	ctrl->dev = dev;
	ctrl->onecell_data.domains = ctrl->domains;
	ctrl->onecell_data.num_domains = NR_DOMAINS;

	for (int i = 0; i < NR_DOMAINS; i++) {
		ret = pxa988_pd_init(ctrl, i, dev);
		if (ret)
			goto err;
	}

	ret = of_genpd_add_provider_onecell(dev->parent->of_node, &ctrl->onecell_data);
	if (ret)
		goto err;

	return 0;

err:
	pxa988_pd_remove(auxdev);
	return ret;
}

static const struct auxiliary_device_id pxa988_pd_id[] = {
	{ .name = "clk_pxa988_apmu.power" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, pxa988_pd_id);

static struct auxiliary_driver pxa988_pd_driver = {
	.probe = pxa988_pd_probe,
	.remove = pxa988_pd_remove,
	.id_table = pxa988_pd_id,
};
module_auxiliary_driver(pxa988_pd_driver);

MODULE_DESCRIPTION("Marvell PXA988 power domain driver");
MODULE_LICENSE("GPL");
