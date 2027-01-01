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
#include <linux/devfreq.h>
#include <linux/device.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/pm_qos.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <dt-bindings/power/marvell,pxa988-power.h>

#define PXA988_VCC_MAIN_VL0_UV	1025000
#define PXA988_VCC_MAIN_VL2_UV	1100000
#define PXA988_VCC_MAIN_MAX_UV	1400000

#define PXA988_DDR_GPU_MIN_KHZ	533000
#define PXA988_DDR_VPU_MIN_KHZ	533000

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
	struct regulator *vcc_main;
	struct mutex vcc_lock; /* Serializes vcc_main active_mask votes */
	unsigned long vcc_active_mask;
	struct devfreq *ddr_devfreq;
	struct dev_pm_qos_request ddr_qos_req;
	struct mutex ddr_lock; /* Serializes ddr_active_mask votes */
	unsigned long ddr_active_mask;
};

struct pxa988_pd_data {
	u32 reg_clk_res_ctrl;
	u32 pwr_state;
	u32 hw_mode;
	u32 min_uv;
	u32 ddr_min_khz;
	u8 id;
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

static int pxa988_pd_vcc_vote(struct pxa988_pd *pd, bool enable)
{
	struct pxa988_pd_ctrl *ctrl = pd->ctrl;
	int min_uv, ret = 0;

	if (!ctrl->vcc_main || !pd->data.min_uv)
		return 0;

	mutex_lock(&ctrl->vcc_lock);
	if (enable)
		ctrl->vcc_active_mask |= BIT(pd->data.id);
	else
		ctrl->vcc_active_mask &= ~BIT(pd->data.id);

	min_uv = ctrl->vcc_active_mask ? PXA988_VCC_MAIN_VL2_UV :
					 PXA988_VCC_MAIN_VL0_UV;
	ret = regulator_set_voltage(ctrl->vcc_main, min_uv,
				    PXA988_VCC_MAIN_MAX_UV);
	mutex_unlock(&ctrl->vcc_lock);

	return ret;
}

static struct pxa988_pd domains[NR_DOMAINS];

static int pxa988_pd_ddr_vote(struct pxa988_pd *pd, bool enable)
{
	struct pxa988_pd_ctrl *ctrl = pd->ctrl;
	u32 min_khz = 0;
	int i, ret;

	if (!ctrl->ddr_devfreq || !pd->data.ddr_min_khz)
		return 0;

	mutex_lock(&ctrl->ddr_lock);
	if (enable)
		ctrl->ddr_active_mask |= BIT(pd->data.id);
	else
		ctrl->ddr_active_mask &= ~BIT(pd->data.id);

	for (i = 0; i < NR_DOMAINS; i++) {
		if (ctrl->ddr_active_mask & BIT(i))
			min_khz = max(min_khz, domains[i].data.ddr_min_khz);
	}

	ret = dev_pm_qos_update_request(&ctrl->ddr_qos_req, min_khz);
	mutex_unlock(&ctrl->ddr_lock);

	return ret < 0 ? ret : 0;
}

static int pxa988_pd_power_on(struct generic_pm_domain *genpd)
{
	struct pxa988_pd *pd = to_pxa988_pd(genpd);
	const struct pxa988_pd_data *data = &pd->data;
	struct pxa988_pd_ctrl *ctrl = pd->ctrl;
	unsigned int status;
	int ret;

	ret = pxa988_pd_vcc_vote(pd, true);
	if (ret) {
		dev_err(ctrl->dev, "failed to raise vcc_main for '%s': %d\n",
			pd->genpd.name, ret);
		return ret;
	}

	ret = pxa988_pd_ddr_vote(pd, true);
	if (ret) {
		dev_err(ctrl->dev, "failed to raise DDR floor for '%s': %d\n",
			pd->genpd.name, ret);
		pxa988_pd_vcc_vote(pd, false);
		return ret;
	}

	regmap_set_bits(ctrl->base, data->reg_clk_res_ctrl, data->hw_mode);
	regmap_write(ctrl->base, APMU_PWR_BLK_TMR_REG, PWR_BLK_TMR_DEFAULT);
	regmap_set_bits(ctrl->base, APMU_PWR_CTRL_REG, data->pwr_state);

	ret = regmap_read_poll_timeout(ctrl->base, APMU_PWR_STATUS_REG, status,
				       status & data->pwr_state,
				       POWER_POLL_SLEEP_US,
				       POWER_ON_LATENCY_US + POWER_POLL_TIMEOUT_US);
	if (ret == -ETIMEDOUT) {
		dev_err(ctrl->dev, "timed out powering on domain '%s'\n",
			pd->genpd.name);
		pxa988_pd_ddr_vote(pd, false);
		pxa988_pd_vcc_vote(pd, false);
	}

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

	ret = regmap_clear_bits(ctrl->base, data->reg_clk_res_ctrl, data->hw_mode);
	if (!ret) {
		pxa988_pd_ddr_vote(pd, false);
		pxa988_pd_vcc_vote(pd, false);
	}

	return ret;
}

/* No separately switchable DSI island is known on PXA988; keep it a stub. */
static int pxa988_dsi_nop(struct generic_pm_domain *genpd)
{
	return 0;
}

#define DOMAIN(_id, _name, ctrl, mode, state, _min_uv, _ddr_min_khz) \
	[_id] = { \
		.data = { \
			.id = _id, \
			.reg_clk_res_ctrl = ctrl, \
			.hw_mode = BIT(mode), \
			.pwr_state = BIT(state), \
			.min_uv = _min_uv, \
			.ddr_min_khz = _ddr_min_khz, \
		}, \
		.genpd = { \
			.name = _name, \
			.power_on = pxa988_pd_power_on, \
			.power_off = pxa988_pd_power_off, \
		}, \
	}

static struct pxa988_pd domains[NR_DOMAINS] = {
	DOMAIN(PXA988_POWER_DOMAIN_GPU, "gpu", 0xcc, 11, 0, PXA988_VCC_MAIN_VL2_UV,
	       PXA988_DDR_GPU_MIN_KHZ),
	DOMAIN(PXA988_POWER_DOMAIN_VPU, "vpu", 0xa4, 19, 2, PXA988_VCC_MAIN_VL2_UV,
	       PXA988_DDR_VPU_MIN_KHZ),
	DOMAIN(PXA988_POWER_DOMAIN_ISP, "isp", 0x38, 15, 4, 0, 0),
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

static void pxa988_pd_regulator_disable(void *data)
{
	regulator_disable(data);
}

static void pxa988_pd_ddr_qos_remove(void *data)
{
	dev_pm_qos_remove_request(data);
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

	mutex_init(&ctrl->vcc_lock);
	mutex_init(&ctrl->ddr_lock);
	auxiliary_set_drvdata(auxdev, ctrl);

	ctrl->base = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(ctrl->base))
		return dev_err_probe(dev, PTR_ERR(ctrl->base), "no regmap available\n");

	ctrl->vcc_main = devm_regulator_get_optional(dev->parent, "vcc-main");
	if (IS_ERR(ctrl->vcc_main)) {
		if (PTR_ERR(ctrl->vcc_main) == -ENODEV)
			ctrl->vcc_main = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(ctrl->vcc_main),
					     "failed to get vcc-main regulator\n");
	} else {
		ret = regulator_enable(ctrl->vcc_main);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, pxa988_pd_regulator_disable,
					       ctrl->vcc_main);
		if (ret)
			return ret;
	}

	if (IS_ENABLED(CONFIG_PM_DEVFREQ)) {
		struct device_node *ddr_np;

		ddr_np = of_parse_phandle(dev->parent->of_node, "devfreq", 0);
		if (ddr_np) {
			bool avail = of_device_is_available(ddr_np);
			struct devfreq *df = avail ? devfreq_get_devfreq_by_node(ddr_np)
						   : ERR_PTR(-ENODEV);

			of_node_put(ddr_np);
			if (IS_ERR(df)) {
				if (PTR_ERR(df) != -ENODEV)
					return dev_err_probe(dev, PTR_ERR(df),
							     "failed to get DDR devfreq\n");
			} else {
				ret = dev_pm_qos_add_request(df->dev.parent, &ctrl->ddr_qos_req,
							     DEV_PM_QOS_MIN_FREQUENCY, 0);
				if (ret < 0)
					return dev_err_probe(dev, ret,
							     "failed to add DDR PM QoS request\n");
				ctrl->ddr_devfreq = df;
				ret = devm_add_action_or_reset(dev, pxa988_pd_ddr_qos_remove,
							       &ctrl->ddr_qos_req);
				if (ret)
					return ret;
			}
		}
	}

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
