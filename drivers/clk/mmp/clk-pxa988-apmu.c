// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 APMU Clock Driver
 */

#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/marvell,pxa988.h>

#include "clk.h"

#define APMU_CCSR		0x00c
#define APMU_CLK_GATE_CTRL	0x040
#define APMU_DSI1		0x044
#define APMU_DISP1		0x04c
#define APMU_CCIC0		0x050
#define APMU_SDH0		0x054
#define APMU_SDH1		0x058
#define APMU_USB		0x05c
#define APMU_GEU		0x068
#define APMU_CCIC_DBG		0x088
#define APMU_VPU		0x0a4
#define APMU_PLL_SEL_STATUS	0x0c4
#define APMU_GC			0x0cc
#define APMU_SDH2		0x0e0
#define APMU_GC2D		0x0f4
#define APMU_CC2SR		0x104

#define APMU_NR_CLKS		23

struct pxa988_apmu_clk_unit {
	struct mmp_clk_unit unit;
	void __iomem *base;
};

struct pxa988_cpu_ro {
	struct clk_hw hw;
	void __iomem *base;
	void __iomem *apbs;
	bool is_twd;
};

#define to_pxa988_cpu_ro(_hw) container_of(_hw, struct pxa988_cpu_ro, hw)

static DEFINE_SPINLOCK(pll1_lock);
static DEFINE_SPINLOCK(sdh0_lock);
static DEFINE_SPINLOCK(sdh1_lock);
static DEFINE_SPINLOCK(sdh2_lock);
static DEFINE_SPINLOCK(disp_lock);
static DEFINE_SPINLOCK(ccic0_lock);
static DEFINE_SPINLOCK(gc_lock);
static DEFINE_SPINLOCK(gc2d_lock);
static DEFINE_SPINLOCK(vpu_lock);

static struct mmp_param_general_gate_clk pll1_gate_clks[] = {
	{PXA988_CLK_PLL1_624_GATE, "pll1_624_gate", "pll1_624", 0,
	 APMU_CLK_GATE_CTRL, 26, 0, &pll1_lock},
	{PXA988_CLK_PLL1_416_GATE, "pll1_416_gate", "pll1_416", 0,
	 APMU_CLK_GATE_CTRL, 27, 0, &pll1_lock},
};

static const char * const sdh_parent_names[] = {"pll1_416", "pll1_624"};
static const char * const disp1_parent_names[] = {"pll1_624", "pll1_416"};
static const char * const dsi_pll_parent_names[] = {"pll3", "pll2", "pll1_624"};
static const char * const periph_parent_names[] = {
	"pll1_416", "pll1_624", "pll2", "pll2p"
};
static const char * const cpu_parent_names[] = {
	"pll1_624", "pll1_1248", "pll2", "pll2p", "pll3p"
};

static struct mmp_clk_mix_config sdh_mix_config = {
	.reg_info = DEFINE_MIX_REG_INFO(3, 8, 1, 6, 11),
};

static struct mmp_clk_mix_config disp1_mix_config = {
	.reg_info = DEFINE_MIX_REG_INFO(5, 10, 1, 6, 0),
};

static struct mmp_clk_mix_config gc_aclk_mix_config = {
	.reg_info = DEFINE_MIX_REG_INFO(3, 17, 2, 20, 16),
};

static struct mmp_clk_mix_config gc_fclk_mix_config = {
	.reg_info = DEFINE_MIX_REG_INFO(3, 12, 2, 6, 15),
};

static struct mmp_clk_mix_config vpu_aclk_mix_config = {
	.reg_info = DEFINE_MIX_REG_INFO(3, 13, 2, 11, 21),
};

static struct mmp_clk_mix_config vpu_fclk_mix_config = {
	.reg_info = DEFINE_MIX_REG_INFO(3, 8, 2, 6, 20),
};

static struct mmp_param_mux_clk apmu_mux_clks[] = {
	{PXA988_CLK_DSI_PLL, "dsi_pll_clk", dsi_pll_parent_names,
	 ARRAY_SIZE(dsi_pll_parent_names), CLK_IGNORE_UNUSED,
	 APMU_DISP1, 24, 2, 0, &disp_lock},
};

static struct mmp_param_gate_clk apmu_gate_clks[] = {
	{PXA988_CLK_SDH_AXI, "sdh_shared_axi", NULL, 0,
	 APMU_SDH0, BIT(3), BIT(3), 0, 0, &sdh0_lock},
	{PXA988_CLK_SDH0, "sdh0_clk", "sdh0_mix_clk",
	 CLK_SET_RATE_PARENT | CLK_SET_RATE_UNGATE,
	 APMU_SDH0, 0x12, 0x12, 0x0, 0, &sdh0_lock},
	{PXA988_CLK_SDH1, "sdh1_clk", "sdh1_mix_clk",
	 CLK_SET_RATE_PARENT | CLK_SET_RATE_UNGATE,
	 APMU_SDH1, 0x12, 0x12, 0x0, 0, &sdh1_lock},
	{PXA988_CLK_SDH2, "sdh2_clk", "sdh2_mix_clk",
	 CLK_SET_RATE_PARENT | CLK_SET_RATE_UNGATE,
	 APMU_SDH2, 0x12, 0x12, 0x0, 0, &sdh2_lock},
	{PXA988_CLK_USB, "usb_clk", NULL, 0,
	 APMU_USB, 0x9, 0x9, 0x1, 0, NULL},
	{PXA988_CLK_DISP_AXI, "disp_axi_clk", NULL, CLK_IGNORE_UNUSED,
	 APMU_DISP1, BIT(3) | BIT(4) | BIT(5),
	 BIT(3) | BIT(4) | BIT(5), 0x0, 0, &disp_lock},
	{PXA988_CLK_DISP1, "disp1_clk", "disp1_mix_clk",
	 CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED,
	 APMU_DISP1, BIT(1) | BIT(0), BIT(1) | BIT(0), 0x0, 0, &disp_lock},
	{PXA988_CLK_DSI_PHY_SLOW, "dsi_phy_slow_clk", NULL, CLK_IGNORE_UNUSED,
	 APMU_DSI1, BIT(2) | BIT(5), BIT(2) | BIT(5), 0x0, 0, &disp_lock},
	{PXA988_CLK_CCIC0, "ccic0_clk", "pll1_416", 0,
	 APMU_CCIC0, 0x1b, 0x1b, 0x0, 0, &ccic0_lock},
	{PXA988_CLK_GC_ACLK, "gc_aclk", "gc_aclk_mix", CLK_SET_RATE_PARENT,
	 APMU_GC, BIT(2), BIT(2), 0x0, 0, &gc_lock},
	{PXA988_CLK_GC, "gc_clk", "gc_fclk_mix", CLK_SET_RATE_PARENT,
	 APMU_GC, BIT(3) | BIT(4), BIT(3) | BIT(4), 0x0, 0, &gc_lock},
	{PXA988_CLK_GC2D_ACLK, "gc2d_aclk", "gc2d_aclk_mix", CLK_SET_RATE_PARENT,
	 APMU_GC2D, BIT(2), BIT(2), 0x0, 0, &gc2d_lock},
	{PXA988_CLK_GC2D, "gc2d_clk", "gc2d_fclk_mix", CLK_SET_RATE_PARENT,
	 APMU_GC2D, BIT(3) | BIT(4), BIT(3) | BIT(4), 0x0, 0, &gc2d_lock},
	{PXA988_CLK_VPU_ACLK, "vpu_aclk", "vpu_aclk_mix", CLK_SET_RATE_PARENT,
	 APMU_VPU, BIT(3), BIT(3), 0x0, 0, &vpu_lock},
	{PXA988_CLK_VPU, "vpu_clk", "vpu_fclk_mix", CLK_SET_RATE_PARENT,
	 APMU_VPU, BIT(4) | BIT(5), BIT(4) | BIT(5), 0x0, 0, &vpu_lock},
	{PXA988_CLK_GEU, "geu_clk", "pll1_d13", 0,
	 APMU_GEU, BIT(0) | BIT(3), BIT(0) | BIT(3), 0x0, 0, NULL},
};

static u8 pxa988_cpu_get_parent(struct clk_hw *hw)
{
	struct pxa988_cpu_ro *cpu = to_pxa988_cpu_ro(hw);
	u32 val = (readl_relaxed(cpu->base + APMU_PLL_SEL_STATUS) >> 2) & 0x3;

	/*
	 * 0: pll1_624, 1: pll1_1248 (or pll3p if APBS+0x108 bit 18 is set),
	 * 2: pll2, 3: pll2p.
	 */
	if (val == 1 && cpu->apbs &&
	    (readl_relaxed(cpu->apbs + 0x108) & BIT(18)))
		return 4;

	return val;
}

static unsigned long pxa988_cpu_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct pxa988_cpu_ro *cpu = to_pxa988_cpu_ro(hw);
	u32 ccsr = readl_relaxed(cpu->base + APMU_CCSR);
	u32 div = (ccsr & 0x7) + 1;

	return parent_rate / div;
}

static const struct clk_ops pxa988_cpu_ro_ops = {
	.get_parent = pxa988_cpu_get_parent,
	.recalc_rate = pxa988_cpu_recalc_rate,
};

static unsigned long pxa988_twd_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct pxa988_cpu_ro *twd = to_pxa988_cpu_ro(hw);
	u32 cc2sr = readl_relaxed(twd->base + APMU_CC2SR);
	u32 div = ((cc2sr & 0x7) + 1) * 4;

	return parent_rate / div;
}

static const struct clk_ops pxa988_twd_ro_ops = {
	.recalc_rate = pxa988_twd_recalc_rate,
};

static void __init pxa988_register_cpu_twd(struct mmp_clk_unit *unit,
					   void __iomem *base)
{
	struct pxa988_cpu_ro *cpu, *twd;
	struct clk_init_data cpu_init = {};
	struct clk_init_data twd_init = {};
	struct device_node *mpmu_np;
	void __iomem *apbs = NULL;
	const char *twd_parent = "cpu_clk";

	mpmu_np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-mpmu");
	if (mpmu_np) {
		apbs = of_iomap(mpmu_np, 1);
		of_node_put(mpmu_np);
	}

	cpu = kzalloc_obj(*cpu);
	if (cpu) {
		cpu_init.name = "cpu_clk";
		cpu_init.ops = &pxa988_cpu_ro_ops;
		cpu_init.parent_names = cpu_parent_names;
		cpu_init.num_parents = ARRAY_SIZE(cpu_parent_names);
		cpu_init.flags = CLK_GET_RATE_NOCACHE;
		cpu->base = base;
		cpu->apbs = apbs;
		cpu->hw.init = &cpu_init;
		if (!clk_hw_register(NULL, &cpu->hw))
			mmp_clk_add(unit, PXA988_CLK_CPU, cpu->hw.clk);
		else
			kfree(cpu);
	}

	twd = kzalloc_obj(*twd);
	if (twd) {
		twd_init.name = "twd_clk";
		twd_init.ops = &pxa988_twd_ro_ops;
		twd_init.parent_names = &twd_parent;
		twd_init.num_parents = 1;
		twd_init.flags = CLK_GET_RATE_NOCACHE;
		twd->base = base;
		twd->is_twd = true;
		twd->hw.init = &twd_init;
		if (!clk_hw_register(NULL, &twd->hw))
			mmp_clk_add(unit, PXA988_CLK_TWD, twd->hw.clk);
		else
			kfree(twd);
	}
}

#define APMU_CCIC_CSI_DPHY_RST	BIT(2)
#define APMU_CCIC_PHY_EN	(BIT(5) | BIT(8) | BIT(9))
#define APMU_CCIC_PHY_DIS	(BIT(5) | BIT(9))
#define APMU_CCIC_PHYCLK_SEL	BIT(7)
#define APMU_CCIC_PHYSLOW_PRER	(0x1a << 10)
#define APMU_CCIC_PHYCLK_MASK	(APMU_CCIC_PHYCLK_SEL | (0x1f << 10))
#define APMU_CCIC_DBG_DPHY_EN	(BIT(25) | BIT(26))

struct pxa988_ccic_phy {
	struct clk_hw hw;
	void __iomem *base;
};

static int pxa988_ccic_phy_enable(struct clk_hw *hw)
{
	struct pxa988_ccic_phy *phy = container_of(hw, struct pxa988_ccic_phy, hw);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&ccic0_lock, flags);
	val = readl_relaxed(phy->base + APMU_CCIC0);
	val &= ~APMU_CCIC_PHYCLK_MASK;
	val |= APMU_CCIC_PHYSLOW_PRER | APMU_CCIC_PHYCLK_SEL;
	val |= APMU_CCIC_CSI_DPHY_RST | APMU_CCIC_PHY_EN;
	writel_relaxed(val, phy->base + APMU_CCIC0);

	val = readl_relaxed(phy->base + APMU_CCIC_DBG);
	val |= APMU_CCIC_DBG_DPHY_EN;
	writel_relaxed(val, phy->base + APMU_CCIC_DBG);
	spin_unlock_irqrestore(&ccic0_lock, flags);

	return 0;
}

static void pxa988_ccic_phy_disable(struct clk_hw *hw)
{
	struct pxa988_ccic_phy *phy = container_of(hw, struct pxa988_ccic_phy, hw);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&ccic0_lock, flags);
	val = readl_relaxed(phy->base + APMU_CCIC0);
	val &= ~(APMU_CCIC_CSI_DPHY_RST | APMU_CCIC_PHY_DIS);
	writel_relaxed(val, phy->base + APMU_CCIC0);

	val = readl_relaxed(phy->base + APMU_CCIC_DBG);
	val &= ~APMU_CCIC_DBG_DPHY_EN;
	writel_relaxed(val, phy->base + APMU_CCIC_DBG);
	spin_unlock_irqrestore(&ccic0_lock, flags);
}

static int pxa988_ccic_phy_is_enabled(struct clk_hw *hw)
{
	struct pxa988_ccic_phy *phy = container_of(hw, struct pxa988_ccic_phy, hw);

	return (readl_relaxed(phy->base + APMU_CCIC0) & APMU_CCIC_PHY_DIS) ==
	       APMU_CCIC_PHY_DIS;
}

static const struct clk_ops pxa988_ccic_phy_ops = {
	.enable = pxa988_ccic_phy_enable,
	.disable = pxa988_ccic_phy_disable,
	.is_enabled = pxa988_ccic_phy_is_enabled,
};

static void __init pxa988_register_ccic_phy(struct mmp_clk_unit *unit,
					    void __iomem *base)
{
	struct pxa988_ccic_phy *phy;
	struct clk_init_data init = {
		.name = "ccic0_phy_clk",
		.ops = &pxa988_ccic_phy_ops,
	};
	struct clk *clk;

	phy = kzalloc_obj(*phy);
	if (!phy)
		return;

	phy->base = base;
	phy->hw.init = &init;
	clk = clk_register(NULL, &phy->hw);
	if (IS_ERR(clk)) {
		kfree(phy);
		return;
	}
	mmp_clk_add(unit, PXA988_CLK_CCIC0_PHY, clk);
}

static void __init pxa988_apmu_clk_init(struct device_node *np)
{
	struct pxa988_apmu_clk_unit *pxa_unit;
	struct mmp_clk_unit *unit;

	pxa_unit = kzalloc_obj(*pxa_unit);
	if (!pxa_unit)
		return;

	pxa_unit->base = of_iomap(np, 0);
	if (!pxa_unit->base) {
		kfree(pxa_unit);
		return;
	}

	unit = &pxa_unit->unit;
	mmp_clk_init(np, unit, APMU_NR_CLKS);

	mmp_register_general_gate_clks(unit, pll1_gate_clks,
				       pxa_unit->base,
				       ARRAY_SIZE(pll1_gate_clks));

	sdh_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_SDH0;
	mmp_clk_register_mix(NULL, "sdh0_mix_clk", sdh_parent_names,
			     ARRAY_SIZE(sdh_parent_names), CLK_SET_RATE_PARENT,
			     &sdh_mix_config, &sdh0_lock);
	sdh_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_SDH1;
	mmp_clk_register_mix(NULL, "sdh1_mix_clk", sdh_parent_names,
			     ARRAY_SIZE(sdh_parent_names), CLK_SET_RATE_PARENT,
			     &sdh_mix_config, &sdh1_lock);
	sdh_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_SDH2;
	mmp_clk_register_mix(NULL, "sdh2_mix_clk", sdh_parent_names,
			     ARRAY_SIZE(sdh_parent_names), CLK_SET_RATE_PARENT,
			     &sdh_mix_config, &sdh2_lock);

	disp1_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_DISP1;
	mmp_clk_register_mix(NULL, "disp1_mix_clk", disp1_parent_names,
			     ARRAY_SIZE(disp1_parent_names),
			     CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED,
			     &disp1_mix_config, &disp_lock);

	gc_aclk_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_GC;
	mmp_clk_register_mix(NULL, "gc_aclk_mix", periph_parent_names,
			     ARRAY_SIZE(periph_parent_names), 0,
			     &gc_aclk_mix_config, &gc_lock);
	gc_fclk_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_GC;
	mmp_clk_register_mix(NULL, "gc_fclk_mix", periph_parent_names,
			     ARRAY_SIZE(periph_parent_names), 0,
			     &gc_fclk_mix_config, &gc_lock);

	gc_aclk_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_GC2D;
	mmp_clk_register_mix(NULL, "gc2d_aclk_mix", periph_parent_names,
			     ARRAY_SIZE(periph_parent_names), 0,
			     &gc_aclk_mix_config, &gc2d_lock);
	gc_fclk_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_GC2D;
	mmp_clk_register_mix(NULL, "gc2d_fclk_mix", periph_parent_names,
			     ARRAY_SIZE(periph_parent_names), 0,
			     &gc_fclk_mix_config, &gc2d_lock);

	vpu_aclk_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_VPU;
	mmp_clk_register_mix(NULL, "vpu_aclk_mix", periph_parent_names,
			     ARRAY_SIZE(periph_parent_names), 0,
			     &vpu_aclk_mix_config, &vpu_lock);
	vpu_fclk_mix_config.reg_info.reg_clk_ctrl = pxa_unit->base + APMU_VPU;
	mmp_clk_register_mix(NULL, "vpu_fclk_mix", periph_parent_names,
			     ARRAY_SIZE(periph_parent_names), 0,
			     &vpu_fclk_mix_config, &vpu_lock);

	mmp_register_mux_clks(unit, apmu_mux_clks, pxa_unit->base,
			      ARRAY_SIZE(apmu_mux_clks));
	mmp_register_gate_clks(unit, apmu_gate_clks, pxa_unit->base,
			       ARRAY_SIZE(apmu_gate_clks));

	pxa988_register_cpu_twd(unit, pxa_unit->base);
	pxa988_register_ccic_phy(unit, pxa_unit->base);
}
CLK_OF_DECLARE_DRIVER(pxa988_apmu, "marvell,pxa988-apmu", pxa988_apmu_clk_init);

static int pxa988_apmu_probe(struct platform_device *pdev)
{
	struct auxiliary_device *adev;

	adev = devm_auxiliary_device_create(&pdev->dev, "power", NULL);
	if (IS_ERR(adev))
		return dev_err_probe(&pdev->dev, PTR_ERR(adev),
				     "Failed to register power controller\n");

	return 0;
}

static const struct of_device_id pxa988_apmu_match_table[] = {
	{ .compatible = "marvell,pxa988-apmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa988_apmu_match_table);

static struct platform_driver pxa988_apmu_driver = {
	.probe = pxa988_apmu_probe,
	.driver = {
		.name = "pxa988-apmu",
		.of_match_table = pxa988_apmu_match_table,
	},
};
builtin_platform_driver(pxa988_apmu_driver);
