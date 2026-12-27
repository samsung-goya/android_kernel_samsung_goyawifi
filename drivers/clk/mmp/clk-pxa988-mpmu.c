// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 MPMU Clock Driver
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#include <dt-bindings/clock/marvell,pxa988.h>

#include "clk.h"

#define MPMU_FCCR		0x08
#define MPMU_UART_PLL		0x14
#define MPMU_VRCR		0x18
#define MPMU_PLL3CR		0x1c
#define MPMU_PLL2CR		0x34
#define MPMU_ISCCR1		0x44
#define MPMU_ACGR		0x1024

#define APBS_PLL2_SWCR		0x104
#define APBS_PLL3_SWCR		0x108

#define MPMU_NR_CLKS		30

struct pxa988_mpmu_clk_unit {
	struct mmp_clk_unit unit;
	void __iomem *base;
	void __iomem *apbs;
};

struct pxa988_pll_ro {
	struct clk_hw hw;
	void __iomem *cr_reg;
	void __iomem *swcr_reg;
	u8 fbd_shift;
	u8 refd_shift;
	u8 div_shift;
	bool is_pll3;
};

#define to_pxa988_pll_ro(_hw) container_of(_hw, struct pxa988_pll_ro, hw)

static DEFINE_SPINLOCK(vrcr_lock);
static DEFINE_SPINLOCK(isccr1_lock);
static DEFINE_SPINLOCK(acgr_lock);
DEFINE_SPINLOCK(pxa988_fccr_lock);

static struct mmp_param_fixed_rate_clk fixed_rate_clks[] = {
	{PXA988_CLK_CLK32, "clk32", NULL, 0, 32768},
	{PXA988_CLK_VCTCXO, "vctcxo", NULL, 0, 26 * HZ_PER_MHZ},
	{PXA988_CLK_PLL1_624, "pll1_624", NULL, 0, 624 * HZ_PER_MHZ},
	{PXA988_CLK_PLL1_416, "pll1_416", NULL, 0, 416 * HZ_PER_MHZ},
	{PXA988_CLK_PLL1_1248, "pll1_1248", NULL, 0, 1248 * HZ_PER_MHZ},
};

static struct mmp_param_fixed_factor_clk fixed_factor_clks[] = {
	{PXA988_CLK_PLL1_D2, "pll1_d2", "pll1_624", 1, 2, 0},
	{PXA988_CLK_PLL1_D4, "pll1_d4", "pll1_d2", 1, 2, 0},
	{PXA988_CLK_PLL1_D6, "pll1_d6", "pll1_d2", 1, 3, 0},
	{PXA988_CLK_PLL1_D8, "pll1_d8", "pll1_d4", 1, 2, 0},
	{PXA988_CLK_PLL1_D12, "pll1_d12", "pll1_d6", 1, 2, 0},
	{PXA988_CLK_PLL1_D13, "pll1_d13", "pll1_624", 1, 13, 0},
	{PXA988_CLK_PLL1_D16, "pll1_d16", "pll1_d8", 1, 2, 0},
	{PXA988_CLK_PLL1_D24, "pll1_d24", "pll1_d12", 1, 2, 0},
	{PXA988_CLK_PLL1_D48, "pll1_d48", "pll1_d24", 1, 2, 0},
	{PXA988_CLK_PLL1_D96, "pll1_d96", "pll1_d48", 1, 2, 0},
	{PXA988_CLK_PLL1_D192, "pll1_d192", "pll1_d96", 1, 2, 0},
	{PXA988_CLK_PLL1_208, "pll1_208", "pll1_d2", 2, 3, 0},
	{PXA988_CLK_PLL1_117, "pll1_117", "pll1_624", 3, 16, 0},
	{PXA988_CLK_PLL1_32, "pll1_32", "pll1_d13", 2, 3, 0},
};

static struct u32_fract uart_factor_tbl[] = {
	{.numerator = 8125, .denominator = 1536},	/* 14.7456 MHz */
};

static struct mmp_clk_factor_masks uart_factor_masks = {
	.factor = 2,
	.num_mask = GENMASK(12, 0),
	.den_mask = GENMASK(12, 0),
	.num_shift = 16,
	.den_shift = 0,
};

static const char * const ssp1_parent_names[] = { "pll1_d2", "vctcxo" };

static struct mmp_clk_factor_masks isccr1_factor_masks = {
	.factor = 1,
	.den_mask = GENMASK(11, 0),
	.num_mask = GENMASK(14, 0),
	.den_shift = 15,
	.num_shift = 0,
};

/* Sorted ascending by output sysclk rate (Fin = vctcxo / 2 = 13 MHz). */
static struct u32_fract isccr1_factor_tbl[] = {
	{ .numerator = 1625, .denominator = 256 },	/* 2.048 MHz (8 kHz) */
	{ .numerator = 8125, .denominator = 3528 },	/* 5.6448 MHz (44.1 kHz) */
	{ .numerator = 1625, .denominator = 768 },	/* 6.144 MHz (48 kHz) */
};

static const struct clk_div_table isccr1_bitclk_div_tbl[] = {
	{ .val = 0, .div = 2 },
	{ .val = 1, .div = 4 },
	{ .val = 2, .div = 6 },
	{ .val = 3, .div = 8 },
	{ }
};

static unsigned int pxa988_pll_post_div(u32 hwval)
{
	switch (hwval) {
	case 0:
		return 1;
	case 2:
		return 2;
	case 4:
		return 3;
	case 5:
		return 4;
	case 7:
		return 6;
	case 8:
		return 8;
	default:
		return 1;
	}
}

static int pxa988_pll_vco_is_enabled(struct clk_hw *hw)
{
	struct pxa988_pll_ro *pll = to_pxa988_pll_ro(hw);
	u32 val = readl_relaxed(pll->cr_reg);

	if (pll->is_pll3)
		return !!(val & (BIT(18) | BIT(19)));

	/* PLL2: ctrl=0 (HW) or ctrl=1 && en=1 (SW) */
	if ((val & BIT(9)) && !(val & BIT(8)))
		return 0;

	return 1;
}

static unsigned long pxa988_pll_vco_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct pxa988_pll_ro *pll = to_pxa988_pll_ro(hw);
	u32 val, refd, fbd;

	if (!pxa988_pll_vco_is_enabled(hw))
		return 0;

	val = readl_relaxed(pll->cr_reg);
	refd = (val >> pll->refd_shift) & 0x1f;
	fbd = (val >> pll->fbd_shift) & 0x1ff;
	if (!refd)
		refd = 1;

	return DIV_ROUND_UP_ULL((u64)parent_rate * fbd, refd);
}

static const struct clk_ops pxa988_pll_vco_ro_ops = {
	.is_enabled = pxa988_pll_vco_is_enabled,
	.recalc_rate = pxa988_pll_vco_recalc_rate,
};

static unsigned long pxa988_pll_out_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct pxa988_pll_ro *pll = to_pxa988_pll_ro(hw);
	u32 val;
	unsigned int div = 1;

	if (pll->swcr_reg) {
		val = readl_relaxed(pll->swcr_reg);
		div = pxa988_pll_post_div((val >> pll->div_shift) & 0xf);
	}

	return parent_rate / div;
}

static const struct clk_ops pxa988_pll_out_ro_ops = {
	.recalc_rate = pxa988_pll_out_recalc_rate,
};

static void __init pxa988_register_pll_ro(struct mmp_clk_unit *unit,
					  unsigned int id, const char *name,
					  const char *parent_name,
					  const struct clk_ops *ops,
					  void __iomem *cr_reg,
					  void __iomem *swcr_reg,
					  u8 fbd_shift, u8 refd_shift,
					  u8 div_shift, bool is_pll3)
{
	struct pxa988_pll_ro *pll;
	struct clk_init_data init = {};
	int ret;

	pll = kzalloc_obj(*pll);
	if (!pll)
		return;

	init.name = name;
	init.ops = ops;
	init.parent_names = parent_name ? &parent_name : NULL;
	init.num_parents = parent_name ? 1 : 0;
	init.flags = CLK_GET_RATE_NOCACHE;

	pll->cr_reg = cr_reg;
	pll->swcr_reg = swcr_reg;
	pll->fbd_shift = fbd_shift;
	pll->refd_shift = refd_shift;
	pll->div_shift = div_shift;
	pll->is_pll3 = is_pll3;
	pll->hw.init = &init;

	ret = clk_hw_register(NULL, &pll->hw);
	if (ret) {
		kfree(pll);
		return;
	}

	mmp_clk_add(unit, id, pll->hw.clk);
}

static void __init pxa988_mpmu_clk_init(struct device_node *np)
{
	struct pxa988_mpmu_clk_unit *pxa_unit;
	struct mmp_clk_unit *unit;
	struct clk *clk;
	void __iomem *apbs_pll2 = NULL;
	void __iomem *apbs_pll3 = NULL;

	pxa_unit = kzalloc_obj(*pxa_unit);
	if (!pxa_unit)
		return;

	pxa_unit->base = of_iomap(np, 0);
	if (!pxa_unit->base) {
		kfree(pxa_unit);
		return;
	}

	pxa_unit->apbs = of_iomap(np, 1);
	if (pxa_unit->apbs) {
		apbs_pll2 = pxa_unit->apbs + APBS_PLL2_SWCR;
		apbs_pll3 = pxa_unit->apbs + APBS_PLL3_SWCR;
	}

	unit = &pxa_unit->unit;
	mmp_clk_init(np, unit, MPMU_NR_CLKS);

	mmp_register_fixed_rate_clks(unit, fixed_rate_clks,
				     ARRAY_SIZE(fixed_rate_clks));
	mmp_register_fixed_factor_clks(unit, fixed_factor_clks,
				       ARRAY_SIZE(fixed_factor_clks));

	clk = mmp_clk_register_factor("uart_pll", "pll1_d4",
				      CLK_SET_RATE_PARENT,
				      pxa_unit->base + MPMU_UART_PLL,
				      &uart_factor_masks, uart_factor_tbl,
				      ARRAY_SIZE(uart_factor_tbl), NULL);
	mmp_clk_add(unit, PXA988_CLK_UART_PLL, clk);

	clk = clk_register_gate(NULL, "vcxo_out", "vctcxo",
				CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED,
				pxa_unit->base + MPMU_VRCR, 8, 0, &vrcr_lock);
	mmp_clk_add(unit, PXA988_CLK_VCXO_OUT, clk);

	clk = clk_register_gate(NULL, "squ_clk", NULL, CLK_IGNORE_UNUSED,
				pxa_unit->base + MPMU_ACGR, 30, 0, &acgr_lock);
	mmp_clk_add(unit, PXA988_CLK_SQU, clk);

	clk = clk_register_mux(NULL, "ssp1_mux", ssp1_parent_names,
			       ARRAY_SIZE(ssp1_parent_names),
			       CLK_SET_RATE_PARENT,
			       pxa_unit->base + MPMU_FCCR, 28, 1, 0,
			       &pxa988_fccr_lock);
	if (!IS_ERR(clk)) {
		struct clk *vctcxo = __clk_lookup("vctcxo");

		if (vctcxo)
			clk_set_parent(clk, vctcxo);
	}
	clk_register_fixed_factor(NULL, "isccr1_pll_d2", "ssp1_mux",
				  CLK_SET_RATE_PARENT, 1, 2);
	clk_register_gate(NULL, "isccr1_base", "isccr1_pll_d2",
			  CLK_SET_RATE_PARENT,
			  pxa_unit->base + MPMU_ISCCR1, 30, 0, &isccr1_lock);
	clk_register_gate(NULL, "isccr1_sysclk", "isccr1_base",
			  CLK_SET_RATE_PARENT,
			  pxa_unit->base + MPMU_ISCCR1, 31, 0, &isccr1_lock);
	clk = mmp_clk_register_factor("isccr1_mn_div", "isccr1_sysclk",
				      CLK_SET_RATE_PARENT,
				      pxa_unit->base + MPMU_ISCCR1,
				      &isccr1_factor_masks, isccr1_factor_tbl,
				      ARRAY_SIZE(isccr1_factor_tbl),
				      &isccr1_lock);
	clk_register_gate(NULL, "isccr1_bitclk_en", "isccr1_mn_div",
			  CLK_SET_RATE_PARENT,
			  pxa_unit->base + MPMU_ISCCR1, 29, 0, &isccr1_lock);
	clk = clk_register_divider_table(NULL, "isccr1", "isccr1_bitclk_en",
					 CLK_SET_RATE_PARENT,
					 pxa_unit->base + MPMU_ISCCR1, 27, 2,
					 0, isccr1_bitclk_div_tbl,
					 &isccr1_lock);
	if (!IS_ERR(clk))
		clk_set_rate(clk, clk_round_rate(clk, 1411200));
	mmp_clk_add(unit, PXA988_CLK_ISCCR1, clk);

	pxa988_register_pll_ro(unit, PXA988_CLK_PLL2_VCO, "pll2_vco",
			       "vctcxo", &pxa988_pll_vco_ro_ops,
			       pxa_unit->base + MPMU_PLL2CR, NULL,
			       10, 19, 0, false);
	pxa988_register_pll_ro(unit, PXA988_CLK_PLL2, "pll2",
			       "pll2_vco", &pxa988_pll_out_ro_ops,
			       NULL, apbs_pll2, 0, 0, 4, false);
	pxa988_register_pll_ro(unit, PXA988_CLK_PLL2P, "pll2p",
			       "pll2_vco", &pxa988_pll_out_ro_ops,
			       NULL, apbs_pll2, 0, 0, 8, false);

	pxa988_register_pll_ro(unit, PXA988_CLK_PLL3_VCO, "pll3_vco",
			       "vctcxo", &pxa988_pll_vco_ro_ops,
			       pxa_unit->base + MPMU_PLL3CR, NULL,
			       5, 0, 0, true);
	pxa988_register_pll_ro(unit, PXA988_CLK_PLL3, "pll3",
			       "pll3_vco", &pxa988_pll_out_ro_ops,
			       NULL, apbs_pll3, 0, 0, 4, true);
	pxa988_register_pll_ro(unit, PXA988_CLK_PLL3P, "pll3p",
			       "pll3_vco", &pxa988_pll_out_ro_ops,
			       NULL, apbs_pll3, 0, 0, 8, true);
}
CLK_OF_DECLARE(pxa988_mpmu, "marvell,pxa988-mpmu", pxa988_mpmu_clk_init);
