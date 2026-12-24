// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 APMU Clock Driver
 */

#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/mmp/pxa988-pm.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#include <dt-bindings/clock/marvell,pxa988.h>

#include "clk.h"

#define APMU_CP_CCR		0x000
#define APMU_CCR		0x004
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
#define APMU_DEBUG		0x088
#define APMU_IMR		0x098
#define APMU_ISR		0x0a0
#define APMU_VPU		0x0a4
#define APMU_MC_HW_SLP_TYPE	0x0b0
#define APMU_PLL_SEL_STATUS	0x0c4
#define APMU_GC			0x0cc
#define APMU_SDH2		0x0e0
#define APMU_GC2D		0x0f4
#define APMU_CC2R		0x100
#define APMU_CC2SR		0x104

#define MPMU_FCCR		0x008
#define MPMU_PLL3CR		0x01c
#define MPMU_FCCR_AXI0_BIT	BIT(19)
#define MPMU_FCCR_DDR_MASK	GENMASK(24, 23)
#define MPMU_FCCR_DDR_SHIFT	23
#define MPMU_FCCR_AXI1_BIT	BIT(25)
#define MPMU_FCCR_MOH_MASK	GENMASK(31, 29)
#define MPMU_FCCR_MOH_SHIFT	29
#define MPMU_PLL3CR_1248_SEL	BIT(18)

#define CIU_CPU_CONF_SRAM_0	0x0c8
#define CIU_CPU_CONF_SRAM_1	0x0cc

#define APMU_CCR_CORE_DIV_MASK	GENMASK(2, 0)
#define APMU_CCR_PD_DIV_MASK	GENMASK(5, 3)
#define APMU_CCR_BA_DIV_MASK	GENMASK(8, 6)
#define APMU_CCR_L2_DIV_MASK	GENMASK(11, 9)
#define APMU_CCR_DDR_DIV_MASK	GENMASK(14, 12)
#define APMU_CCR_DDR_DIV_SHIFT	12
#define APMU_CCR_BUS_DIV_MASK	GENMASK(17, 15)
#define APMU_CCR_BUS_DIV_SHIFT	15
#define APMU_CCR_ASYNC_ALL	GENMASK(23, 18)
#define APMU_CCR_CORE_FC_REQ	BIT(24)
#define APMU_CCR_DDR_FC_REQ	BIT(25)
#define APMU_CCR_BUS_FC_REQ	BIT(26)
#define APMU_CCR_ALLOW_SPD_CHG	BIT(27)
#define APMU_CCR_RD_ST_CLEAR	BIT(31)

#define APMU_MC_TBL_IDX_MASK	GENMASK(5, 3)
#define APMU_MC_TBL_IDX_SHIFT	3
#define APMU_MC_TBL_FC_DIS	BIT(6)

#define APMU_CCSR_CP_RD_STATUS	BIT(24)
#define APMU_CCSR_AP_RD_STATUS	BIT(25)

#define APMU_CC2R_PERI_DIV_MASK	GENMASK(2, 0)

#define APMU_ISR_AP_FC_DONE	BIT(1)
#define APMU_DEBUG_CP_HALT_MASK	BIT(3)
#define APMU_DEBUG_CP_CLK_MASK	BIT(0)
#define APMU_DEBUG_CA9_HALT_ACK	BIT(1)
#define APMU_DEBUG_AP_WFI_FC	BIT(21)
#define APMU_DEBUG_CP_WFI_FC	BIT(22)
#define APMU_DEBUG_LCD_BLANK	BIT(27)

#define APMU_NR_CLKS		24

struct pxa988_apmu_clk_unit {
	struct mmp_clk_unit unit;
	void __iomem *base;
};

struct pxa988_cpu_clk {
	struct clk_hw hw;
	void __iomem *base;
	void __iomem *mpmu;
	void __iomem *ciu;
	void __iomem *dmcu;
};

#define to_pxa988_cpu_clk(_hw) container_of(_hw, struct pxa988_cpu_clk, hw)

/* Serializes AP-CP frequency change handshake across CPU and DDR clocks. */
static DEFINE_SPINLOCK(pxa988_fc_lock);
DEFINE_RAW_SPINLOCK(pxa988_cc2_lock);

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

struct pxa988_cpu_opp {
	u8 parent_idx;
	u8 ap_clk_sel;
	u8 pclk_div;
	u8 l2clk_div;
	u8 pdclk_div;
	u8 baclk_div;
	u8 peri_div;
	u32 l1_rtc;
	u32 l2_rtc;
};

static const struct pxa988_cpu_opp pxa988_cpu_opps[] = {
	{	/* 312 MHz (pll1_624 / 2) */
		.parent_idx = 0,
		.ap_clk_sel = 0,
		.pclk_div = 1,
		.l2clk_div = 0,
		.pdclk_div = 1,
		.baclk_div = 1,
		.peri_div = 1,
		.l1_rtc = 0x88888888,
		.l2_rtc = 0x00008444,
	},
	{	/* 624 MHz (pll1_624 / 1) */
		.parent_idx = 0,
		.ap_clk_sel = 0,
		.pclk_div = 0,
		.l2clk_div = 1,
		.pdclk_div = 0,
		.baclk_div = 1,
		.peri_div = 1,
		.l1_rtc = 0x88888888,
		.l2_rtc = 0x00008444,
	},
	{	/* 800 MHz (LPDDR400) or 1066 MHz (LPDDR533) from pll2 */
		.parent_idx = 2,
		.ap_clk_sel = 2,
		.pclk_div = 0,
		.l2clk_div = 1,
		.pdclk_div = 0,
		.baclk_div = 1,
		.peri_div = 1,
		.l1_rtc = 0x99999999,
		.l2_rtc = 0x00009555,
	},
	{	/* 1205 MHz (pll3p / 1) */
		.parent_idx = 4,
		.ap_clk_sel = 1,
		.pclk_div = 0,
		.l2clk_div = 1,
		.pdclk_div = 0,
		.baclk_div = 1,
		.peri_div = 1,
		.l1_rtc = 0xAAAAAAAA,
		.l2_rtc = 0x0000A555,
	},
};

static u8 pxa988_cpu_get_parent(struct clk_hw *hw)
{
	struct pxa988_cpu_clk *cpu = to_pxa988_cpu_clk(hw);
	u32 val = (readl_relaxed(cpu->base + APMU_PLL_SEL_STATUS) >> 2) & 0x3;

	/*
	 * 0: pll1_624, 1: pll1_1248 (or pll3p if MPMU_PLL3CR bit 18 is set),
	 * 2: pll2, 3: pll2p.
	 */
	if (val == 1 && cpu->mpmu &&
	    (readl_relaxed(cpu->mpmu + MPMU_PLL3CR) & MPMU_PLL3CR_1248_SEL))
		return 4;

	return val;
}

static unsigned long pxa988_cpu_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct pxa988_cpu_clk *cpu = to_pxa988_cpu_clk(hw);
	u32 ccsr = readl_relaxed(cpu->base + APMU_CCSR);
	u32 div = (ccsr & APMU_CCR_CORE_DIV_MASK) + 1;

	return parent_rate / div;
}

static void pxa988_cpu_clr_aprd_status(void __iomem *base)
{
	u32 val = readl_relaxed(base + APMU_CCR);

	writel_relaxed(val | APMU_CCR_RD_ST_CLEAR, base + APMU_CCR);
	writel_relaxed(val & ~APMU_CCR_RD_ST_CLEAR, base + APMU_CCR);
}

static int pxa988_cpu_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	struct clk_hw *best_parent = NULL;
	unsigned long best_parent_rate = 0;
	unsigned long best_rate = 0;
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pxa988_cpu_opps); i++) {
		const struct pxa988_cpu_opp *opp = &pxa988_cpu_opps[i];
		struct clk_hw *parent;
		unsigned long p_rate, rate, diff;

		parent = clk_hw_get_parent_by_index(hw, opp->parent_idx);
		if (!parent)
			continue;

		p_rate = clk_hw_get_rate(parent);
		if (!p_rate)
			continue;

		rate = p_rate / (opp->pclk_div + 1);
		diff = abs_diff(rate, req->rate);
		if (diff < best_diff) {
			best_diff = diff;
			best_rate = rate;
			best_parent = parent;
			best_parent_rate = p_rate;
		}
	}

	if (!best_parent)
		return -EINVAL;

	req->best_parent_hw = best_parent;
	req->best_parent_rate = best_parent_rate;
	req->rate = best_rate;

	return 0;
}

static const struct pxa988_cpu_opp *
pxa988_cpu_find_opp(struct clk_hw *hw, u8 parent_idx, unsigned long rate,
		    unsigned long parent_rate)
{
	const struct pxa988_cpu_opp *best = NULL;
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pxa988_cpu_opps); i++) {
		const struct pxa988_cpu_opp *opp = &pxa988_cpu_opps[i];
		unsigned long opp_rate, diff;

		if (opp->parent_idx != parent_idx)
			continue;

		opp_rate = parent_rate / (opp->pclk_div + 1);
		diff = abs_diff(opp_rate, rate);
		if (diff < best_diff) {
			best_diff = diff;
			best = opp;
		}
	}

	return best;
}

static void pxa988_cpu_set_sram_rtc(struct pxa988_cpu_clk *cpu,
				    const struct pxa988_cpu_opp *opp,
				    unsigned long parent_rate)
{
	u32 l1_rtc = opp->l1_rtc;
	u32 l2_rtc = opp->l2_rtc;

	if (!cpu->ciu)
		return;

	/* LPDDR400 (800 MHz) uses lower SRAM timing than LPDDR533 (1066 MHz). */
	if (opp->parent_idx == 2 && parent_rate <= 900 * HZ_PER_MHZ) {
		l1_rtc = 0x88888888;
		l2_rtc = 0x00008444;
	}

	writel_relaxed(l1_rtc, cpu->ciu + CIU_CPU_CONF_SRAM_0);
	writel_relaxed(l2_rtc, cpu->ciu + CIU_CPU_CONF_SRAM_1);
}

static int pxa988_cpu_apply_opp(struct pxa988_cpu_clk *cpu,
				const struct pxa988_cpu_opp *opp,
				unsigned long old_rate,
				unsigned long new_rate,
				unsigned long parent_rate)
{
	unsigned long flags, fccr_flags;
	u32 val, ccsr, cc2r;
	int ret;

	if (!cpu->mpmu)
		return -ENODEV;

	pxa988_c2_disable();
	spin_lock_irqsave(&pxa988_fc_lock, flags);

	/* Raise SRAM RTC/WTC before increasing frequency. */
	if (new_rate > old_rate)
		pxa988_cpu_set_sram_rtc(cpu, opp, parent_rate);

	/* Ensure CP allows AP frequency change. */
	val = readl_relaxed(cpu->base + APMU_CP_CCR);
	if (!(val & APMU_CCR_ALLOW_SPD_CHG))
		writel_relaxed(val | APMU_CCR_ALLOW_SPD_CHG,
			       cpu->base + APMU_CP_CCR);

	/* Clear any stale AP FC done status before triggering. */
	val = readl_relaxed(cpu->base + APMU_ISR);
	if (val & APMU_ISR_AP_FC_DONE)
		writel_relaxed(val & ~APMU_ISR_AP_FC_DONE,
			       cpu->base + APMU_ISR);

	/* Acquire AP-CP mutual exclusion lock on APMU_CCSR. */
	ret = readl_relaxed_poll_timeout_atomic(cpu->base + APMU_CCSR, ccsr,
						!(ccsr & APMU_CCSR_CP_RD_STATUS) &&
						(ccsr & APMU_CCSR_AP_RD_STATUS),
						1, 100000);
	if (ret) {
		pr_err("%s: failed to acquire AP FC lock (CCSR=0x%x)\n",
		       __func__, ccsr);
		pxa988_cpu_clr_aprd_status(cpu->base);
		spin_unlock_irqrestore(&pxa988_fc_lock, flags);
		pxa988_c2_enable();
		return ret;
	}

	/* Select PLL3P vs PLL1_1248 when using sel=1, and update MPMU_FCCR. */
	spin_lock_irqsave(&pxa988_fccr_lock, fccr_flags);
	if (opp->parent_idx == 4) {
		val = readl_relaxed(cpu->mpmu + MPMU_PLL3CR);
		val |= MPMU_PLL3CR_1248_SEL;
		writel_relaxed(val, cpu->mpmu + MPMU_PLL3CR);
	}
	val = readl_relaxed(cpu->mpmu + MPMU_FCCR);
	val &= ~MPMU_FCCR_MOH_MASK;
	val |= (opp->ap_clk_sel << MPMU_FCCR_MOH_SHIFT) & MPMU_FCCR_MOH_MASK;
	writel_relaxed(val, cpu->mpmu + MPMU_FCCR);
	spin_unlock_irqrestore(&pxa988_fccr_lock, fccr_flags);

	/* Keep TWD divider (/8 of cpu_clk) synchronized. */
	raw_spin_lock(&pxa988_cc2_lock);
	cc2r = readl_relaxed(cpu->base + APMU_CC2R);
	cc2r &= ~APMU_CC2R_PERI_DIV_MASK;
	cc2r |= opp->peri_div & APMU_CC2R_PERI_DIV_MASK;
	writel_relaxed(cc2r, cpu->base + APMU_CC2R);
	raw_spin_unlock(&pxa988_cc2_lock);

	/* Program core/L2/PD/BA dividers and trigger core frequency change. */
	val = readl_relaxed(cpu->base + APMU_CCR);
	val &= ~(APMU_CCR_CORE_DIV_MASK | APMU_CCR_PD_DIV_MASK |
		 APMU_CCR_BA_DIV_MASK | APMU_CCR_L2_DIV_MASK);
	val |= (opp->pclk_div & 0x7) |
	       ((opp->pdclk_div & 0x7) << 3) |
	       ((opp->baclk_div & 0x7) << 6) |
	       ((opp->l2clk_div & 0x7) << 9) |
	       APMU_CCR_ALLOW_SPD_CHG |
	       APMU_CCR_CORE_FC_REQ;
	writel_relaxed(val, cpu->base + APMU_CCR);

	ret = readl_relaxed_poll_timeout_atomic(cpu->base + APMU_ISR, val,
						val & APMU_ISR_AP_FC_DONE,
						1, 1000);
	if (ret)
		pr_err("%s: AP frequency change timeout (ISR=0x%x)\n",
		       __func__, val);

	/* Clear AP FC done signal and FC request bit. */
	writel_relaxed(val & ~APMU_ISR_AP_FC_DONE, cpu->base + APMU_ISR);
	val = readl_relaxed(cpu->base + APMU_CCR);
	writel_relaxed(val & ~APMU_CCR_CORE_FC_REQ, cpu->base + APMU_CCR);

	pxa988_cpu_clr_aprd_status(cpu->base);

	/* Lower SRAM RTC/WTC after decreasing frequency. */
	if (new_rate < old_rate)
		pxa988_cpu_set_sram_rtc(cpu, opp, parent_rate);

	spin_unlock_irqrestore(&pxa988_fc_lock, flags);
	pxa988_c2_enable();

	return ret;
}

static int pxa988_cpu_set_rate_and_parent(struct clk_hw *hw, unsigned long rate,
					  unsigned long parent_rate, u8 index)
{
	struct pxa988_cpu_clk *cpu = to_pxa988_cpu_clk(hw);
	const struct pxa988_cpu_opp *opp;
	unsigned long old_rate = clk_hw_get_rate(hw);

	opp = pxa988_cpu_find_opp(hw, index, rate, parent_rate);
	if (!opp)
		return -EINVAL;

	return pxa988_cpu_apply_opp(cpu, opp, old_rate, rate, parent_rate);
}

static int pxa988_cpu_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	u8 index = pxa988_cpu_get_parent(hw);

	return pxa988_cpu_set_rate_and_parent(hw, rate, parent_rate, index);
}

static int pxa988_cpu_set_parent(struct clk_hw *hw, u8 index)
{
	struct clk_hw *parent = clk_hw_get_parent_by_index(hw, index);
	unsigned long parent_rate;

	if (!parent)
		return -EINVAL;

	parent_rate = clk_hw_get_rate(parent);
	return pxa988_cpu_set_rate_and_parent(hw, parent_rate, parent_rate,
					      index);
}

static const struct clk_ops pxa988_cpu_ops = {
	.get_parent = pxa988_cpu_get_parent,
	.set_parent = pxa988_cpu_set_parent,
	.recalc_rate = pxa988_cpu_recalc_rate,
	.determine_rate = pxa988_cpu_determine_rate,
	.set_rate = pxa988_cpu_set_rate,
	.set_rate_and_parent = pxa988_cpu_set_rate_and_parent,
};

static unsigned long pxa988_twd_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct pxa988_cpu_clk *twd = to_pxa988_cpu_clk(hw);
	u32 cc2sr = readl_relaxed(twd->base + APMU_CC2SR);
	u32 div = ((cc2sr & 0x7) + 1) * 4;

	return parent_rate / div;
}

static const struct clk_ops pxa988_twd_ro_ops = {
	.recalc_rate = pxa988_twd_recalc_rate,
};

struct pxa988_ddr_opp {
	u8 ddr_sel;	/* parent index in periph_parent_names & FCCR[24:23] */
	u8 dclk_div;	/* CCR[14:12]: dclk = parent / (2 * (div + 1)) */
	u8 tbl_idx;	/* DMCU timing table index (1, 3, or 5) */
	u8 axi_sel;	/* FCCR[25],[19] */
	u8 aclk_div;	/* CCR[17:15]: aclk = axi_src / (div + 1) */
};

static const struct pxa988_ddr_opp pxa988_ddr_opps[] = {
	{	/* 156 MHz DDR (pll1_624 / 4), 78 MHz AXI (pll1_624 / 8) */
		.ddr_sel = 1,
		.dclk_div = 1,
		.tbl_idx = 1,
		.axi_sel = 1,
		.aclk_div = 7,
	},
	{	/* 312 MHz DDR (pll1_624 / 2), 156 MHz AXI (pll1_624 / 4) */
		.ddr_sel = 1,
		.dclk_div = 0,
		.tbl_idx = 3,
		.axi_sel = 1,
		.aclk_div = 3,
	},
	{	/* 533 MHz (LPDDR533) or 400 MHz (LPDDR400) from pll2p / 2 */
		.ddr_sel = 3,
		.dclk_div = 0,
		.tbl_idx = 5,
		.axi_sel = 0,	/* pll1_416 / 2 = 208 MHz (adjusted for 400M) */
		.aclk_div = 1,
	},
};

/* DDR controller: indirect access to its hardware sequence tables */
#define DMCU_HWTCTRL		0x1c0
#define DMCU_HWTDAT0		0x1c8
#define DMCU_HWTDAT1		0x1cc
#define DMCU_HWT_END		BIT(17)

#define DMCU_PHY_CTRL14		0x24c
#define PHY_CTRL14_DLL_RESET	BIT(29)
#define PHY_CTRL14_DLL_UPDATE	BIT(30)
#define PHY_CTRL14_PHY_SYNC	BIT(31)

static void pxa988_ddr_tbl_write(void __iomem *dmcu, u32 index, u32 reg,
				 u32 val)
{
	writel_relaxed(val, dmcu + DMCU_HWTDAT0);
	writel_relaxed(reg, dmcu + DMCU_HWTDAT1);
	writel(index, dmcu + DMCU_HWTCTRL);
}

/*
 * The DDR controller runs table 0 when it leaves D1 or a deeper state. Below
 * 400 MHz the PHY bypasses its DLL; above, the DLL must be reset and updated.
 */
static void pxa988_ddr_set_wake_tbl(void __iomem *dmcu, bool dll)
{
	u32 i = 0;

	if (!dmcu)
		return;

	pxa988_ddr_tbl_write(dmcu, i++, 0xc, 0);
	if (dll) {
		pxa988_ddr_tbl_write(dmcu, i++, DMCU_PHY_CTRL14,
				     PHY_CTRL14_DLL_RESET);
		pxa988_ddr_tbl_write(dmcu, i++, DMCU_PHY_CTRL14,
				     PHY_CTRL14_DLL_UPDATE);
	}
	pxa988_ddr_tbl_write(dmcu, i, DMCU_PHY_CTRL14 | DMCU_HWT_END,
			     PHY_CTRL14_PHY_SYNC);
}

static u8 pxa988_ddr_get_parent(struct clk_hw *hw)
{
	struct pxa988_cpu_clk *ddr = to_pxa988_cpu_clk(hw);

	return (readl_relaxed(ddr->base + APMU_PLL_SEL_STATUS) >> 4) & 0x3;
}

static unsigned long pxa988_ddr_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct pxa988_cpu_clk *ddr = to_pxa988_cpu_clk(hw);
	u32 ccsr = readl_relaxed(ddr->base + APMU_CCSR);
	u32 div = ((ccsr & APMU_CCR_DDR_DIV_MASK) >> APMU_CCR_DDR_DIV_SHIFT) + 1;

	return parent_rate / (2 * div);
}

static int pxa988_ddr_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	struct clk_hw *best_parent = NULL;
	unsigned long best_parent_rate = 0;
	unsigned long best_rate = 0;
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pxa988_ddr_opps); i++) {
		const struct pxa988_ddr_opp *opp = &pxa988_ddr_opps[i];
		struct clk_hw *parent;
		unsigned long p_rate, rate, diff;

		parent = clk_hw_get_parent_by_index(hw, opp->ddr_sel);
		if (!parent)
			continue;

		p_rate = clk_hw_get_rate(parent);
		if (!p_rate)
			continue;

		rate = p_rate / (2 * (opp->dclk_div + 1));
		diff = abs_diff(rate, req->rate);
		if (diff < best_diff) {
			best_diff = diff;
			best_rate = rate;
			best_parent = parent;
			best_parent_rate = p_rate;
		}
	}

	if (!best_parent)
		return -EINVAL;

	req->best_parent_hw = best_parent;
	req->best_parent_rate = best_parent_rate;
	req->rate = best_rate;

	return 0;
}

static const struct pxa988_ddr_opp *
pxa988_ddr_find_opp(u8 parent_idx, unsigned long rate, unsigned long parent_rate)
{
	const struct pxa988_ddr_opp *best = NULL;
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pxa988_ddr_opps); i++) {
		const struct pxa988_ddr_opp *opp = &pxa988_ddr_opps[i];
		unsigned long opp_rate, diff;

		if (opp->ddr_sel != parent_idx)
			continue;

		opp_rate = parent_rate / (2 * (opp->dclk_div + 1));
		diff = abs_diff(opp_rate, rate);
		if (diff < best_diff) {
			best_diff = diff;
			best = opp;
		}
	}

	return best;
}

static int pxa988_ddr_set_rate_and_parent(struct clk_hw *hw, unsigned long rate,
					  unsigned long parent_rate, u8 index)
{
	struct pxa988_cpu_clk *ddr = to_pxa988_cpu_clk(hw);
	const struct pxa988_ddr_opp *opp;
	unsigned long flags, fccr_flags;
	u8 axi_sel, aclk_div;
	u32 val, ccsr;
	int ret;

	if (!ddr->mpmu)
		return -ENODEV;

	opp = pxa988_ddr_find_opp(index, rate, parent_rate);
	if (!opp)
		return -EINVAL;

	axi_sel = opp->axi_sel;
	aclk_div = opp->aclk_div;
	/* LPDDR400 (pll2p = 800 MHz) uses pll2p / 4 = 200 MHz for AXI. */
	if (opp->ddr_sel == 3 && parent_rate <= 900 * HZ_PER_MHZ) {
		axi_sel = 3;
		aclk_div = 3;
	}

	pxa988_c2_disable();
	spin_lock_irqsave(&pxa988_fc_lock, flags);

	val = readl_relaxed(ddr->base + APMU_CP_CCR);
	if (!(val & APMU_CCR_ALLOW_SPD_CHG))
		writel_relaxed(val | APMU_CCR_ALLOW_SPD_CHG,
			       ddr->base + APMU_CP_CCR);

	val = readl_relaxed(ddr->base + APMU_ISR);
	if (val & APMU_ISR_AP_FC_DONE)
		writel_relaxed(val & ~APMU_ISR_AP_FC_DONE,
			       ddr->base + APMU_ISR);

	ret = readl_relaxed_poll_timeout_atomic(ddr->base + APMU_CCSR, ccsr,
						!(ccsr & APMU_CCSR_CP_RD_STATUS) &&
						(ccsr & APMU_CCSR_AP_RD_STATUS),
						1, 100000);
	if (ret) {
		pr_err("%s: failed to acquire AP FC lock (CCSR=0x%x)\n",
		       __func__, ccsr);
		pxa988_cpu_clr_aprd_status(ddr->base);
		spin_unlock_irqrestore(&pxa988_fc_lock, flags);
		pxa988_c2_enable();
		return ret;
	}

	spin_lock_irqsave(&pxa988_fccr_lock, fccr_flags);
	val = readl_relaxed(ddr->mpmu + MPMU_FCCR);
	val &= ~(MPMU_FCCR_DDR_MASK | MPMU_FCCR_AXI0_BIT | MPMU_FCCR_AXI1_BIT);
	val |= (opp->ddr_sel << MPMU_FCCR_DDR_SHIFT) & MPMU_FCCR_DDR_MASK;
	if (axi_sel & BIT(0))
		val |= MPMU_FCCR_AXI0_BIT;
	if (axi_sel & BIT(1))
		val |= MPMU_FCCR_AXI1_BIT;
	writel_relaxed(val, ddr->mpmu + MPMU_FCCR);
	spin_unlock_irqrestore(&pxa988_fccr_lock, fccr_flags);

	/* Enable table-based DDR FC and select DMCU timing table index. */
	val = readl_relaxed(ddr->base + APMU_MC_HW_SLP_TYPE);
	val &= ~(APMU_MC_TBL_FC_DIS | APMU_MC_TBL_IDX_MASK);
	val |= (opp->tbl_idx << APMU_MC_TBL_IDX_SHIFT) & APMU_MC_TBL_IDX_MASK;
	writel_relaxed(val, ddr->base + APMU_MC_HW_SLP_TYPE);

	/* Program DDR/AXI dividers and trigger combined DDR+AXI FC. */
	val = readl_relaxed(ddr->base + APMU_CCR);
	val &= ~(APMU_CCR_DDR_DIV_MASK | APMU_CCR_BUS_DIV_MASK);
	val |= ((opp->dclk_div << APMU_CCR_DDR_DIV_SHIFT) & APMU_CCR_DDR_DIV_MASK) |
	       ((aclk_div << APMU_CCR_BUS_DIV_SHIFT) & APMU_CCR_BUS_DIV_MASK) |
	       APMU_CCR_ALLOW_SPD_CHG |
	       APMU_CCR_DDR_FC_REQ |
	       APMU_CCR_BUS_FC_REQ;
	writel_relaxed(val, ddr->base + APMU_CCR);

	ret = readl_relaxed_poll_timeout_atomic(ddr->base + APMU_ISR, val,
						val & APMU_ISR_AP_FC_DONE,
						1, 1000);
	if (ret)
		pr_err("%s: DDR/AXI FC timeout (ISR=0x%x)\n", __func__, val);

	writel_relaxed(val & ~APMU_ISR_AP_FC_DONE, ddr->base + APMU_ISR);
	val = readl_relaxed(ddr->base + APMU_CCR);
	val &= ~(APMU_CCR_DDR_FC_REQ | APMU_CCR_BUS_FC_REQ);
	writel_relaxed(val, ddr->base + APMU_CCR);

	/* Only the pll2p rates (ddr_sel 3) are 400 MHz or more. */
	if (!ret)
		pxa988_ddr_set_wake_tbl(ddr->dmcu, opp->ddr_sel == 3);

	pxa988_cpu_clr_aprd_status(ddr->base);
	spin_unlock_irqrestore(&pxa988_fc_lock, flags);
	pxa988_c2_enable();

	return ret;
}

static int pxa988_ddr_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	return pxa988_ddr_set_rate_and_parent(hw, rate, parent_rate,
					      pxa988_ddr_get_parent(hw));
}

static int pxa988_ddr_set_parent(struct clk_hw *hw, u8 index)
{
	struct clk_hw *parent = clk_hw_get_parent_by_index(hw, index);
	unsigned long parent_rate;

	if (!parent)
		return -EINVAL;

	parent_rate = clk_hw_get_rate(parent);
	return pxa988_ddr_set_rate_and_parent(hw, parent_rate / 2, parent_rate,
					      index);
}

static const struct clk_ops pxa988_ddr_ops = {
	.get_parent = pxa988_ddr_get_parent,
	.set_parent = pxa988_ddr_set_parent,
	.recalc_rate = pxa988_ddr_recalc_rate,
	.determine_rate = pxa988_ddr_determine_rate,
	.set_rate = pxa988_ddr_set_rate,
	.set_rate_and_parent = pxa988_ddr_set_rate_and_parent,
};

static void __init pxa988_init_fc_setting(void __iomem *base)
{
	u32 val;

	writel_relaxed(APMU_ISR_AP_FC_DONE, base + APMU_IMR);

	val = readl_relaxed(base + APMU_CP_CCR);
	val |= APMU_CCR_ALLOW_SPD_CHG;
	writel_relaxed(val, base + APMU_CP_CCR);

	val = readl_relaxed(base + APMU_DEBUG);
	val |= APMU_DEBUG_CA9_HALT_ACK | APMU_DEBUG_AP_WFI_FC |
	       APMU_DEBUG_CP_WFI_FC | APMU_DEBUG_CP_CLK_MASK |
	       APMU_DEBUG_CP_HALT_MASK | APMU_DEBUG_LCD_BLANK;
	writel_relaxed(val, base + APMU_DEBUG);

	val = readl_relaxed(base + APMU_CCR);
	val |= APMU_CCR_ASYNC_ALL | APMU_CCR_ALLOW_SPD_CHG;
	writel_relaxed(val, base + APMU_CCR);
}

static void __init pxa988_register_cpu_twd(struct mmp_clk_unit *unit,
					   void __iomem *base)
{
	struct pxa988_cpu_clk *cpu, *twd, *ddr;
	struct clk_init_data cpu_init = {};
	struct clk_init_data twd_init = {};
	struct clk_init_data ddr_init = {};
	struct device_node *np;
	void __iomem *mpmu = NULL;
	void __iomem *ciu = NULL;
	void __iomem *dmcu = NULL;
	const char *twd_parent = "cpu_clk";

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-mpmu");
	if (np) {
		mpmu = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-ciu");
	if (np) {
		ciu = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-dmcu");
	if (np) {
		dmcu = of_iomap(np, 0);
		of_node_put(np);
	}

	pxa988_init_fc_setting(base);

	cpu = kzalloc_obj(*cpu);
	if (cpu) {
		cpu_init.name = "cpu_clk";
		cpu_init.ops = &pxa988_cpu_ops;
		cpu_init.parent_names = cpu_parent_names;
		cpu_init.num_parents = ARRAY_SIZE(cpu_parent_names);
		cpu_init.flags = CLK_GET_RATE_NOCACHE;
		cpu->base = base;
		cpu->mpmu = mpmu;
		cpu->ciu = ciu;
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
		twd->hw.init = &twd_init;
		if (!clk_hw_register(NULL, &twd->hw))
			mmp_clk_add(unit, PXA988_CLK_TWD, twd->hw.clk);
		else
			kfree(twd);
	}

	ddr = kzalloc_obj(*ddr);
	if (ddr) {
		ddr_init.name = "ddr_clk";
		ddr_init.ops = &pxa988_ddr_ops;
		ddr_init.parent_names = periph_parent_names;
		ddr_init.num_parents = ARRAY_SIZE(periph_parent_names);
		ddr_init.flags = CLK_GET_RATE_NOCACHE;
		ddr->base = base;
		ddr->mpmu = mpmu;
		ddr->dmcu = dmcu;
		ddr->hw.init = &ddr_init;
		if (!clk_hw_register(NULL, &ddr->hw)) {
			mmp_clk_add(unit, PXA988_CLK_DDR, ddr->hw.clk);
			/* pll2 or pll2p: the DLL sequence is always safe */
			pxa988_ddr_set_wake_tbl(dmcu,
						pxa988_ddr_get_parent(&ddr->hw) >= 2);
		} else {
			kfree(ddr);
		}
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
