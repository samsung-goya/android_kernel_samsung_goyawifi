// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 Hardware DVC (Dynamic Voltage Control) Regulator Driver
 *
 * Drives the MPMU hardware DVC state machine (0xd4052000) and companion
 * 88PM800/88PM822 BUCK1 4-level voltage registers using GEU silicon speed-bin
 * fuses, exposing VCC_MAIN as a standard Linux regulator for shared-rail
 * aggregation across CPUFreq, DDR devfreq, GPU, and VPU.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/88pm80x.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/seq_file.h>

/* MPMU DVC register offsets (base 0xd4052000) */
#define DVC_DVCR		0x00
#define DVC_VL01STR		0x04
#define DVC_VL12STR		0x08
#define DVC_VL23STR		0x0c
#define DVC_AP			0x20
#define DVC_CP			0x24
#define DVC_DP			0x28
#define DVC_APSUB		0x2c
#define DVC_CHIP		0x30
#define DVC_STATUS		0x40
#define DVC_IMR			0x50
#define DVC_ISR			0x54

#define DVC_DVCR_LPM_AVC_EN	BIT(0)
#define DVC_DVCR_ACT_AVC_EN	BIT(1)

#define DVC_XP_LPM_VL_MASK	GENMASK(2, 0)
#define DVC_XP_LPM_AVC_EN	BIT(3)
#define DVC_XP_ACT_VL_SHIFT	4
#define DVC_XP_ACT_VL_MASK	GENMASK(6, 4)
#define DVC_XP_ACT_VCREQ	BIT(7)

#define DVC_APSUB_IDLE_VL_MASK	GENMASK(2, 0)
#define DVC_APSUB_IDLE_EN	BIT(3)
#define DVC_APSUB_NUDR_SLP_EN	BIT(11)

#define DVC_CHIP_NUDR_SLP_EN	BIT(3)
#define DVC_CHIP_UDR_SLP_EN	BIT(7)

#define DVC_STATUS_VL_SHIFT	1
#define DVC_STATUS_VL_MASK	GENMASK(3, 1)

#define DVC_ISR_AP_DONE		BIT(0)
#define DVC_ISR_CP_DONE		BIT(1)
#define DVC_ISR_DP_DONE		BIT(2)

#define DVC_STR_MASK		GENMASK(15, 0)

/* GEU fuse offsets (base 0xd4201400) */
#define GEU_MAINFUSE_31_00	0x10
#define GEU_MAINFUSE_63_32	0x14
#define GEU_MAINFUSE_95_64	0x18
#define GEU_BLOCK0_224_255	0x20

/* 88PM800/88PM822 BUCK1 DVC registers (power page) */
#define PM800_BUCK1_BASE	0x3c
#define PM800_BUCK1_MIN_UV	600000
#define PM800_BUCK1_STEP_UV	12500
#define PM800_BUCK1_MAX_REG	0x4f

#define PXA988_DVC_NUM_VL	4
#define PXA988_NUM_PROFILES	9

/* Threshold microvolts requested by consumers for VL0..VL3 across all profiles */
#define PXA988_DVC_VL0_REQ_UV	1025000
#define PXA988_DVC_VL1_REQ_UV	1050000
#define PXA988_DVC_VL2_REQ_UV	1100000
#define PXA988_DVC_VL3_REQ_UV	1187500

/*
 * PXA988/PXA986 A0 SVC voltage table (uV), exact 12.5 mV PMIC steps.
 * Indexed by GEU silicon profile [0..8] and hardware level [VL0..VL3].
 */
static const u32 pxa988_a0_svc_uv[PXA988_NUM_PROFILES][PXA988_DVC_NUM_VL] = {
	{ 1025000, 1137500, 1275000, 1350000 }, /* profile 0 (default) */
	{ 1025000, 1100000, 1100000, 1187500 }, /* profile 1 */
	{ 1025000, 1100000, 1112500, 1200000 }, /* profile 2 */
	{ 1025000, 1100000, 1137500, 1212500 }, /* profile 3 */
	{ 1025000, 1100000, 1150000, 1237500 }, /* profile 4 */
	{ 1025000, 1100000, 1175000, 1262500 }, /* profile 5 */
	{ 1025000, 1100000, 1200000, 1287500 }, /* profile 6 */
	{ 1025000, 1137500, 1225000, 1312500 }, /* profile 7 */
	{ 1025000, 1137500, 1275000, 1350000 }, /* profile 8 */
};

/* Conservative fallback for non-SVC / Z3 silicon (uV). */
static const u32 pxa988_z3_fallback_uv[PXA988_DVC_NUM_VL] = {
	1300000, 1300000, 1350000, 1400000,
};

struct pxa988_dvc {
	struct device *dev;
	void __iomem *base;
	struct regmap *pmic_base;
	struct regmap *pmic_power;
	struct regulator_desc desc;
	struct dentry *debugfs_dir;
	struct mutex lock; /* Serializes boot_floor_active and DVC_AP updates */
	u32 vl_uv[PXA988_DVC_NUM_VL];
	u32 cp_min_vl;
	u32 profile;
	u32 dro_avg;
	unsigned int target_vl;
	bool boot_floor_active;
	bool is_a0_svc;
	bool pin_swapped;
};

static struct pxa988_dvc *pxa988_dvc_instance;

static unsigned int pxa988_decode_profile(u32 fuses)
{
	unsigned int profile = 0;
	u32 pattern = 3;
	unsigned int i;

	for (i = 0; i < PXA988_NUM_PROFILES; i++) {
		pattern |= 3U << (i * 2);
		if (pattern == fuses)
			profile = i + 1;
	}

	return profile;
}

static int pxa988_dvc_read_fuses(struct pxa988_dvc *dvc)
{
	struct device_node *geu_np;
	void __iomem *geu_base;
	struct clk *geu_clk;
	u32 fuse0, fuse1, fuse2, block0;
	int ret;

	geu_np = of_parse_phandle(dvc->dev->of_node, "marvell,geu", 0);
	if (!geu_np) {
		dev_warn(dvc->dev, "no marvell,geu node; using profile 0\n");
		memcpy(dvc->vl_uv, pxa988_a0_svc_uv[0], sizeof(dvc->vl_uv));
		return 0;
	}

	geu_base = of_iomap(geu_np, 0);
	of_node_put(geu_np);
	if (!geu_base)
		return -ENOMEM;

	geu_clk = devm_clk_get(dvc->dev, NULL);
	if (IS_ERR(geu_clk)) {
		iounmap(geu_base);
		return dev_err_probe(dvc->dev, PTR_ERR(geu_clk),
				     "failed to get GEU clock\n");
	}

	ret = clk_prepare_enable(geu_clk);
	if (ret) {
		iounmap(geu_base);
		return ret;
	}

	udelay(10);
	fuse0 = readl_relaxed(geu_base + GEU_MAINFUSE_31_00);
	fuse1 = readl_relaxed(geu_base + GEU_MAINFUSE_63_32);
	fuse2 = readl_relaxed(geu_base + GEU_MAINFUSE_95_64);
	block0 = readl_relaxed(geu_base + GEU_BLOCK0_224_255);

	clk_disable_unprepare(geu_clk);
	iounmap(geu_base);

	dvc->dro_avg = (fuse2 >> 4) & 0x3ff;
	dvc->is_a0_svc = ((block0 >> 14) & 0x3) == 0x3;
	dvc->profile = pxa988_decode_profile((block0 >> 16) & 0xffff);
	if (dvc->profile >= PXA988_NUM_PROFILES)
		dvc->profile = 0;

	if (dvc->is_a0_svc)
		memcpy(dvc->vl_uv, pxa988_a0_svc_uv[dvc->profile],
		       sizeof(dvc->vl_uv));
	else
		memcpy(dvc->vl_uv, pxa988_z3_fallback_uv, sizeof(dvc->vl_uv));

	dev_info(dvc->dev,
		 "GEU ULT=%08x%08x DRO=%u A0_SVC=%u profile=%u VL=[%u,%u,%u,%u] uV\n",
		 fuse1, fuse0, dvc->dro_avg, dvc->is_a0_svc, dvc->profile,
		 dvc->vl_uv[0], dvc->vl_uv[1], dvc->vl_uv[2], dvc->vl_uv[3]);

	return 0;
}

static unsigned int pxa988_dvc_pmic_slot(struct pxa988_dvc *dvc, unsigned int vl)
{
	if (dvc->pin_swapped) {
		if (vl == 1)
			return 2;
		if (vl == 2)
			return 1;
	}

	return vl;
}

static int pxa988_dvc_write_pmic_vl(struct pxa988_dvc *dvc, unsigned int vl,
				    u32 uv)
{
	unsigned int slot = pxa988_dvc_pmic_slot(dvc, vl);
	unsigned int regval;

	if (uv < PM800_BUCK1_MIN_UV)
		uv = PM800_BUCK1_MIN_UV;

	regval = DIV_ROUND_UP(uv - PM800_BUCK1_MIN_UV, PM800_BUCK1_STEP_UV);
	if (regval > PM800_BUCK1_MAX_REG)
		regval = PM800_BUCK1_MAX_REG;

	return regmap_write(dvc->pmic_power, PM800_BUCK1_BASE + slot, regval);
}

static u32 pxa988_dvc_stable_ticks(u32 uv1, u32 uv2)
{
	u32 diff = abs_diff(uv1, uv2);
	/*
	 * 26 MHz VCTCXO (26 ticks/us), 12.5 mV/us PMIC ramp + 10 us launch/sync
	 * margin (8 us PMIC launch + 2 us safety margin).
	 */
	u32 ticks = (DIV_ROUND_UP(diff, PM800_BUCK1_STEP_UV) + 10) * 26;

	return min_t(u32, ticks, DVC_STR_MASK);
}

static void pxa988_dvc_clear_ap_isr(struct pxa988_dvc *dvc)
{
	/* W0C: write 0 to clear AP_DONE while leaving CP_DONE/DP_DONE untouched */
	writel(DVC_ISR_CP_DONE | DVC_ISR_DP_DONE, dvc->base + DVC_ISR);
	readl(dvc->base + DVC_ISR);
}

/*
 * DDR, GPU and VPU can keep running in C2 (AP LPM) and D1p (APSUB idle), so
 * those states need the active level too. Sleep levels stay at VL0.
 */
static void pxa988_dvc_set_idle_vl(struct pxa988_dvc *dvc, unsigned int vl)
{
	u32 val;

	val = readl(dvc->base + DVC_AP);
	val &= ~(DVC_XP_LPM_VL_MASK | DVC_XP_ACT_VCREQ);
	val |= vl | DVC_XP_LPM_AVC_EN;
	writel(val, dvc->base + DVC_AP);

	val = readl(dvc->base + DVC_APSUB);
	val &= ~DVC_APSUB_IDLE_VL_MASK;
	val |= vl | DVC_APSUB_IDLE_EN;
	writel(val, dvc->base + DVC_APSUB);
}

static int pxa988_dvc_set_ap_vl(struct pxa988_dvc *dvc, unsigned int vl)
{
	u32 val, cur_vl;
	int ret;

	pxa988_dvc_set_idle_vl(dvc, vl);

	cur_vl = (readl(dvc->base + DVC_STATUS) & DVC_STATUS_VL_MASK) >>
		 DVC_STATUS_VL_SHIFT;
	if (cur_vl == vl)
		return 0;

	pxa988_dvc_clear_ap_isr(dvc);

	val = readl(dvc->base + DVC_AP);
	val &= ~DVC_XP_ACT_VL_MASK;
	val |= (vl << DVC_XP_ACT_VL_SHIFT) | DVC_XP_ACT_VCREQ;
	writel(val, dvc->base + DVC_AP);

	ret = readl_poll_timeout_atomic(dvc->base + DVC_ISR, val,
					val & DVC_ISR_AP_DONE,
					1, 5000);
	if (ret)
		dev_err(dvc->dev, "AP DVC timeout targeting VL%u (ISR=0x%x STATUS=0x%x)\n",
			vl, val, readl(dvc->base + DVC_STATUS));

	pxa988_dvc_clear_ap_isr(dvc);

	/* Ensure PMIC ramp completes even if AP_DONE asserts early. */
	if (vl > cur_vl)
		udelay(40);

	return ret;
}

static int pxa988_dvc_list_voltage(struct regulator_dev *rdev,
				   unsigned int selector)
{
	struct pxa988_dvc *dvc = rdev_get_drvdata(rdev);

	if (selector >= PXA988_DVC_NUM_VL)
		return -EINVAL;

	return dvc->vl_uv[selector];
}

static int pxa988_dvc_map_voltage(struct regulator_dev *rdev,
				  int min_uV, int max_uV)
{
	struct pxa988_dvc *dvc = rdev_get_drvdata(rdev);
	unsigned int sel;

	if (min_uV <= PXA988_DVC_VL0_REQ_UV)
		sel = 0;
	else if (min_uV <= PXA988_DVC_VL1_REQ_UV)
		sel = 1;
	else if (min_uV <= PXA988_DVC_VL2_REQ_UV)
		sel = 2;
	else
		sel = 3;

	while (sel < PXA988_DVC_NUM_VL && dvc->vl_uv[sel] < min_uV)
		sel++;

	if (sel >= PXA988_DVC_NUM_VL || dvc->vl_uv[sel] > max_uV)
		return -EINVAL;

	return sel;
}

static int pxa988_dvc_set_voltage_sel(struct regulator_dev *rdev,
				      unsigned int selector)
{
	struct pxa988_dvc *dvc = rdev_get_drvdata(rdev);
	unsigned int hw_vl;
	int ret;

	if (selector >= PXA988_DVC_NUM_VL)
		return -EINVAL;

	mutex_lock(&dvc->lock);
	/*
	 * Route VL1/VL2 consumers to VL3 (avoiding an observed hang on the
	 * PXA988 hardware DVC VL2 -> VL3 transition under dual-core load).
	 * Low OPPs (<= 624 MHz CPU, <= 312 MHz DDR) still drop cleanly to VL0.
	 */
	hw_vl = selector ? (PXA988_DVC_NUM_VL - 1) : 0;
	dvc->target_vl = hw_vl;
	if (dvc->boot_floor_active)
		hw_vl = PXA988_DVC_NUM_VL - 1;
	ret = pxa988_dvc_set_ap_vl(dvc, hw_vl);
	mutex_unlock(&dvc->lock);

	return ret;
}

static int pxa988_dvc_get_voltage_sel(struct regulator_dev *rdev)
{
	struct pxa988_dvc *dvc = rdev_get_drvdata(rdev);
	u32 status = readl_relaxed(dvc->base + DVC_STATUS);

	return (status & DVC_STATUS_VL_MASK) >> DVC_STATUS_VL_SHIFT;
}

static const struct regulator_ops pxa988_dvc_regulator_ops = {
	.list_voltage = pxa988_dvc_list_voltage,
	.map_voltage = pxa988_dvc_map_voltage,
	.set_voltage_sel = pxa988_dvc_set_voltage_sel,
	.get_voltage_sel = pxa988_dvc_get_voltage_sel,
};

static int pxa988_dvc_hw_init(struct pxa988_dvc *dvc)
{
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_dvc;
	u32 val, ticks;
	int ret;

	/* Ensure PMIC DVC mode is enabled (WAKEUP1 bit 7). */
	ret = regmap_update_bits(dvc->pmic_base, PM800_WAKEUP1,
				 PM800_WAKEUP1_PWR_HOLD,
				 PM800_WAKEUP1_PWR_HOLD);
	if (ret)
		return ret;

	/*
	 * S-Boot boots with GPIO43/44 = 00 selecting BUCK1_0 (0x3C).
	 * Program VL3, VL2, VL1 FIRST before switching pins or lowering VL0!
	 */
	ret = pxa988_dvc_write_pmic_vl(dvc, 3, dvc->vl_uv[3]);
	if (ret)
		return ret;
	ret = pxa988_dvc_write_pmic_vl(dvc, 2, dvc->vl_uv[2]);
	if (ret)
		return ret;
	ret = pxa988_dvc_write_pmic_vl(dvc, 1, dvc->vl_uv[1]);
	if (ret)
		return ret;

	/* Program PMIC ramp stabilization timers (VL0<->VL1, VL1<->VL2, VL2<->VL3). */
	{
		u32 st_uv[PXA988_DVC_NUM_VL];

		memcpy(st_uv, dvc->vl_uv, sizeof(st_uv));
		if (dvc->pin_swapped)
			swap(st_uv[1], st_uv[2]);

		ticks = pxa988_dvc_stable_ticks(st_uv[0], st_uv[1]);
		writel_relaxed(ticks, dvc->base + DVC_VL01STR);
		ticks = pxa988_dvc_stable_ticks(st_uv[1], st_uv[2]);
		writel_relaxed(ticks, dvc->base + DVC_VL12STR);
		ticks = pxa988_dvc_stable_ticks(st_uv[2], st_uv[3]);
		writel_relaxed(ticks, dvc->base + DVC_VL23STR);
	}

	/* Switch GPIO43/GPIO44 to AF6 (PMU DVC outputs) if named state exists. */
	pinctrl = devm_pinctrl_get(dvc->dev);
	if (!IS_ERR(pinctrl)) {
		pins_dvc = pinctrl_lookup_state(pinctrl, "dvc");
		if (!IS_ERR(pins_dvc)) {
			ret = pinctrl_select_state(pinctrl, pins_dvc);
			if (ret)
				return ret;
		}
	}

	/* Enable global active & LPM HW DVC and unmask AP VC done status. */
	val = readl_relaxed(dvc->base + DVC_DVCR);
	val |= DVC_DVCR_ACT_AVC_EN | DVC_DVCR_LPM_AVC_EN;
	writel_relaxed(val, dvc->base + DVC_DVCR);

	val = readl_relaxed(dvc->base + DVC_IMR);
	val |= DVC_ISR_AP_DONE | DVC_ISR_CP_DONE | DVC_ISR_DP_DONE;
	writel_relaxed(val, dvc->base + DVC_IMR);

	/* Transition hardware DVC to VL3 (0x3F) before touching VL0 (0x3C). */
	ret = pxa988_dvc_set_ap_vl(dvc, 3);
	if (ret)
		return ret;

	/* Now safe to program VL0 (0x3C) to 1025 mV. */
	ret = pxa988_dvc_write_pmic_vl(dvc, 0, dvc->vl_uv[0]);
	if (ret)
		return ret;

	/* Configure CP/DP active votes (VL0 on Wi-Fi-only, VL2 on 3G) and LPM VL0. */
	val = ((dvc->cp_min_vl << DVC_XP_ACT_VL_SHIFT) & DVC_XP_ACT_VL_MASK) |
	      DVC_XP_LPM_AVC_EN | DVC_XP_ACT_VCREQ;
	writel_relaxed(val, dvc->base + DVC_CP);
	writel_relaxed(val, dvc->base + DVC_DP);

	/* Auto-drop to VL0 in D1/D2; pxa988_dvc_set_idle_vl() handles C2/D1p. */
	val = readl_relaxed(dvc->base + DVC_APSUB);
	val &= ~GENMASK(10, 8);
	val |= DVC_APSUB_NUDR_SLP_EN;
	writel_relaxed(val, dvc->base + DVC_APSUB);

	val = readl_relaxed(dvc->base + DVC_CHIP);
	val &= ~(GENMASK(2, 0) | GENMASK(6, 4));
	val |= DVC_CHIP_NUDR_SLP_EN | DVC_CHIP_UDR_SLP_EN;
	writel_relaxed(val, dvc->base + DVC_CHIP);

	return 0;
}

static int pxa988_dvc_status_show(struct seq_file *s, void *data)
{
	struct pxa988_dvc *dvc = s->private;
	u32 status = readl_relaxed(dvc->base + DVC_STATUS);
	u32 cur_vl = (status & DVC_STATUS_VL_MASK) >> DVC_STATUS_VL_SHIFT;

	seq_printf(s, "profile:   %u (A0_SVC=%u, DRO=%u)\n",
		   dvc->profile, dvc->is_a0_svc, dvc->dro_avg);
	seq_printf(s, "pin_swap:  %u, cp_min_vl: %u\n",
		   dvc->pin_swapped, dvc->cp_min_vl);
	seq_printf(s, "VL0..VL3:  %u / %u / %u / %u uV\n",
		   dvc->vl_uv[0], dvc->vl_uv[1], dvc->vl_uv[2], dvc->vl_uv[3]);
	seq_printf(s, "DVC_AP:    0x%08x\n", readl_relaxed(dvc->base + DVC_AP));
	seq_printf(s, "DVC_CP:    0x%08x\n", readl_relaxed(dvc->base + DVC_CP));
	seq_printf(s, "DVC_DP:    0x%08x\n", readl_relaxed(dvc->base + DVC_DP));
	seq_printf(s, "DVC_APSUB: 0x%08x\n", readl_relaxed(dvc->base + DVC_APSUB));
	seq_printf(s, "DVC_CHIP:  0x%08x\n", readl_relaxed(dvc->base + DVC_CHIP));
	seq_printf(s, "DVC_STAT:  0x%08x (active VL%u = %u uV)\n",
		   status, cur_vl,
		   cur_vl < PXA988_DVC_NUM_VL ? dvc->vl_uv[cur_vl] : 0);
	seq_printf(s, "DVC_DVCR:  0x%08x IMR=0x%08x ISR=0x%08x\n",
		   readl_relaxed(dvc->base + DVC_DVCR),
		   readl_relaxed(dvc->base + DVC_IMR),
		   readl_relaxed(dvc->base + DVC_ISR));
	seq_printf(s, "DVC_STR:   01=0x%08x 12=0x%08x 23=0x%08x\n",
		   readl_relaxed(dvc->base + DVC_VL01STR),
		   readl_relaxed(dvc->base + DVC_VL12STR),
		   readl_relaxed(dvc->base + DVC_VL23STR));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pxa988_dvc_status);

static void pxa988_dvc_put_device(void *data)
{
	put_device(data);
}

static void pxa988_dvc_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static int pxa988_dvc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *pmic_np;
	struct i2c_client *pmic_client;
	struct pm80x_chip *chip;
	struct pxa988_dvc *dvc;
	struct regulator_config config = {};
	struct regulator_dev *rdev;
	int ret;

	dvc = devm_kzalloc(dev, sizeof(*dvc), GFP_KERNEL);
	if (!dvc)
		return -ENOMEM;

	dvc->dev = dev;
	mutex_init(&dvc->lock);
	dvc->target_vl = PXA988_DVC_NUM_VL - 1;
	dvc->boot_floor_active = true;
	dvc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dvc->base))
		return PTR_ERR(dvc->base);

	pmic_np = of_parse_phandle(dev->of_node, "marvell,pmic", 0);
	if (!pmic_np)
		return dev_err_probe(dev, -ENODEV, "missing marvell,pmic phandle\n");

	pmic_client = of_find_i2c_device_by_node(pmic_np);
	of_node_put(pmic_np);
	if (!pmic_client)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(dev, pxa988_dvc_put_device,
				       &pmic_client->dev);
	if (ret)
		return ret;

	chip = i2c_get_clientdata(pmic_client);
	if (!chip || !chip->regmap || !chip->subchip ||
	    !chip->subchip->regmap_power)
		return -EPROBE_DEFER;

	dvc->pmic_base = chip->regmap;
	dvc->pmic_power = chip->subchip->regmap_power;
	dvc->pin_swapped = of_property_read_bool(dev->of_node,
						 "marvell,dvc-pin-swapped");
	of_property_read_u32(dev->of_node, "marvell,cp-min-vl", &dvc->cp_min_vl);
	if (dvc->cp_min_vl >= PXA988_DVC_NUM_VL)
		dvc->cp_min_vl = 0;

	ret = pxa988_dvc_read_fuses(dvc);
	if (ret)
		return ret;

	ret = pxa988_dvc_hw_init(dvc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize HW DVC\n");

	dvc->desc.name = "pxa988-dvc";
	dvc->desc.type = REGULATOR_VOLTAGE;
	dvc->desc.owner = THIS_MODULE;
	dvc->desc.ops = &pxa988_dvc_regulator_ops;
	dvc->desc.n_voltages = PXA988_DVC_NUM_VL;

	config.dev = dev;
	config.of_node = dev->of_node;
	config.init_data = of_get_regulator_init_data(dev, dev->of_node,
						      &dvc->desc);
	config.driver_data = dvc;

	rdev = devm_regulator_register(dev, &dvc->desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register DVC regulator\n");

	pxa988_dvc_instance = dvc;

	dvc->debugfs_dir = debugfs_create_dir("pxa988_dvc", NULL);
	if (!IS_ERR_OR_NULL(dvc->debugfs_dir)) {
		debugfs_create_file("status", 0444, dvc->debugfs_dir, dvc,
				    &pxa988_dvc_status_fops);
		devm_add_action_or_reset(dev, pxa988_dvc_debugfs_remove,
					 dvc->debugfs_dir);
	}

	return 0;
}

static const struct of_device_id pxa988_dvc_of_match[] = {
	{ .compatible = "marvell,pxa988-dvc" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa988_dvc_of_match);

static struct platform_driver pxa988_dvc_driver = {
	.probe = pxa988_dvc_probe,
	.driver = {
		.name = "pxa988-dvc-regulator",
		.of_match_table = pxa988_dvc_of_match,
	},
};
module_platform_driver(pxa988_dvc_driver);

static int __init pxa988_dvc_release_boot_floor(void)
{
	struct pxa988_dvc *dvc = pxa988_dvc_instance;

	if (!dvc)
		return 0;

	mutex_lock(&dvc->lock);
	dvc->boot_floor_active = false;
	pxa988_dvc_set_ap_vl(dvc, dvc->target_vl);
	mutex_unlock(&dvc->lock);

	dev_info(dvc->dev, "released boot VL3 floor (active VL%u = %u uV)\n",
		 dvc->target_vl, dvc->vl_uv[dvc->target_vl]);

	return 0;
}
late_initcall_sync(pxa988_dvc_release_boot_floor);

MODULE_DESCRIPTION("Marvell PXA988/PXA986 Hardware DVC Regulator Driver");
MODULE_LICENSE("GPL");
