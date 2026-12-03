// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 APBCP Clock & Reset Driver
 */

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/marvell,pxa988.h>

#include "clk.h"
#include "reset.h"

#define APBCP_UART2		0x1c
#define APBCP_TWSI2		0x28
#define APBCP_SSP4		0x34
#define APBCP_AICER		0x38

#define APBCP_NR_CLKS		5

struct pxa988_apbcp_clk_unit {
	struct mmp_clk_unit unit;
	void __iomem *base;
};

static DEFINE_SPINLOCK(uart2_lock);
static DEFINE_SPINLOCK(twsi2_lock);

static const char * const uart_parent_names[] = {"pll1_117", "uart_pll"};

static const struct clk_div_table twsi2_div_table[] = {
	{ .val = 0, .div = 19 },
	{ .val = 1, .div = 12 },
	{ .val = 2, .div = 10 },
	{ .val = 0, .div = 0 },
};

static struct mmp_param_mux_clk apbcp_mux_clks[] = {
	{0, "uart2_mux", uart_parent_names, ARRAY_SIZE(uart_parent_names),
	 CLK_SET_RATE_PARENT, APBCP_UART2, 4, 3, 0, &uart2_lock},
};

static struct mmp_param_gate_clk apbcp_gate_clks[] = {
	{PXA988_CLK_UART2, "uart2_clk", "uart2_mux", CLK_SET_RATE_PARENT,
	 APBCP_UART2, 0x3, 0x3, 0x0, 0, &uart2_lock},
	{PXA988_CLK_TWSI2, "twsi2_clk", "twsi2_div",
	 CLK_SET_RATE_PARENT | CLK_IS_CRITICAL,
	 APBCP_TWSI2, 0x3, 0x3, 0x0, 0, &twsi2_lock},
	{PXA988_CLK_SSP4, "ssp4_clk", "vctcxo", 0,
	 APBCP_SSP4, 0x3, 0x3, 0x0, 0, NULL},
	{PXA988_CLK_RIPC, "ripc_clk", NULL, CLK_IS_CRITICAL,
	 APBCP_AICER, 0x3, 0x2, 0x0, 0, NULL},
};

static void __init pxa988_apbcp_reset_init(struct device_node *np,
					   struct pxa988_apbcp_clk_unit *pxa_unit)
{
	struct mmp_clk_reset_cell *cells;
	int nr_cells = ARRAY_SIZE(apbcp_gate_clks);
	int i;

	cells = kcalloc(nr_cells, sizeof(*cells), GFP_KERNEL);
	if (!cells)
		return;

	for (i = 0; i < nr_cells; i++) {
		cells[i].clk_id = apbcp_gate_clks[i].id;
		cells[i].reg = pxa_unit->base + apbcp_gate_clks[i].offset;
		cells[i].bits = BIT(2);
		cells[i].flags = 0;
		cells[i].lock = apbcp_gate_clks[i].lock;
	}

	mmp_clk_reset_register(np, cells, nr_cells);
}

static void __init pxa988_apbcp_clk_init(struct device_node *np)
{
	struct pxa988_apbcp_clk_unit *pxa_unit;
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
	mmp_clk_init(np, unit, APBCP_NR_CLKS);

	clk_hw_register_divider_table(NULL, "twsi2_div", "pll1_624",
				      CLK_SET_RATE_PARENT,
				      pxa_unit->base + APBCP_TWSI2,
				      3, 2, 0, twsi2_div_table, &twsi2_lock);

	mmp_register_mux_clks(unit, apbcp_mux_clks, pxa_unit->base,
			      ARRAY_SIZE(apbcp_mux_clks));
	mmp_register_gate_clks(unit, apbcp_gate_clks, pxa_unit->base,
			       ARRAY_SIZE(apbcp_gate_clks));

	pxa988_apbcp_reset_init(np, pxa_unit);
}
CLK_OF_DECLARE(pxa988_apbcp, "marvell,pxa988-apbcp", pxa988_apbcp_clk_init);
