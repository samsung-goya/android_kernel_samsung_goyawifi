// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 APBC Clock & Reset Driver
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

#define APBC_UART0		0x00
#define APBC_UART1		0x04
#define APBC_GPIO		0x08
#define APBC_PWM0		0x0c
#define APBC_PWM1		0x10
#define APBC_PWM2		0x14
#define APBC_PWM3		0x18
#define APBC_SSP0		0x1c
#define APBC_SSP1		0x20
#define APBC_IPC		0x24
#define APBC_RTC		0x28
#define APBC_TWSI0		0x2c
#define APBC_KPC		0x30
#define APBC_TIMER0		0x34
#define APBC_DROTS		0x58
#define APBC_TWSI1		0x60

#define APBC_NR_CLKS		17

struct pxa988_apbc_clk_unit {
	struct mmp_clk_unit unit;
	void __iomem *base;
};

static DEFINE_SPINLOCK(pwm0_lock);
static DEFINE_SPINLOCK(pwm2_lock);
static DEFINE_SPINLOCK(uart0_lock);
static DEFINE_SPINLOCK(uart1_lock);
static DEFINE_SPINLOCK(ssp0_lock);
static DEFINE_SPINLOCK(timer0_lock);
static DEFINE_SPINLOCK(twsi0_lock);
static DEFINE_SPINLOCK(twsi1_lock);

static const char * const uart_parent_names[] = {"pll1_117", "uart_pll"};
static const char * const ssp_parent_names[] = {
	"pll1_d96", "pll1_d48", "pll1_d24", "pll1_d12"
};
static const char * const timer_parent_names[] = {
	"pll1_d48", "clk32", "pll1_d96", "pll1_d192"
};

static const struct clk_div_table twsi_div_table[] = {
	{ .val = 0, .div = 19 },
	{ .val = 1, .div = 12 },
	{ .val = 2, .div = 10 },
	{ .val = 0, .div = 0 },
};

static struct mmp_param_mux_clk apbc_mux_clks[] = {
	{0, "uart0_mux", uart_parent_names, ARRAY_SIZE(uart_parent_names),
	 CLK_SET_RATE_PARENT, APBC_UART0, 4, 3, 0, &uart0_lock},
	{0, "uart1_mux", uart_parent_names, ARRAY_SIZE(uart_parent_names),
	 CLK_SET_RATE_PARENT, APBC_UART1, 4, 3, 0, &uart1_lock},
	{0, "ssp0_mux", ssp_parent_names, ARRAY_SIZE(ssp_parent_names),
	 0, APBC_SSP0, 4, 3, 0, &ssp0_lock},
	{0, "timer0_mux", timer_parent_names, ARRAY_SIZE(timer_parent_names),
	 CLK_SET_RATE_PARENT, APBC_TIMER0, 4, 3, 0, &timer0_lock},
};

static struct mmp_param_gate_clk apbc_gate_clks[] = {
	{PXA988_CLK_UART0, "uart0_clk", "uart0_mux", CLK_SET_RATE_PARENT,
	 APBC_UART0, 0x3, 0x3, 0x0, 0, &uart0_lock},
	{PXA988_CLK_UART1, "uart1_clk", "uart1_mux", CLK_SET_RATE_PARENT,
	 APBC_UART1, 0x3, 0x3, 0x0, 0, &uart1_lock},
	{PXA988_CLK_GPIO, "gpio_clk", "vctcxo", CLK_SET_RATE_PARENT,
	 APBC_GPIO, 0x3, 0x3, 0x0, 0, NULL},
	{PXA988_CLK_PWM1, "pwm1_clk", "pwm01_apb_share", CLK_SET_RATE_PARENT,
	 APBC_PWM1, 0x2, 0x2, 0x0, 0, NULL},
	{PXA988_CLK_PWM3, "pwm3_clk", "pwm23_apb_share", CLK_SET_RATE_PARENT,
	 APBC_PWM3, 0x2, 0x2, 0x0, 0, NULL},
	{PXA988_CLK_SSP0, "ssp0_clk", "ssp0_mux", 0,
	 APBC_SSP0, 0x3, 0x3, 0x0, 0, &ssp0_lock},
	{PXA988_CLK_SSP1, "ssp1_clk", "vctcxo", 0,
	 APBC_SSP1, 0x3, 0x3, 0x0, 0, NULL},
	{PXA988_CLK_IPC, "ipc_clk", NULL, CLK_IS_CRITICAL,
	 APBC_IPC, 0x3, 0x3, 0x0, 0, NULL},
	{PXA988_CLK_RTC, "rtc_clk", "clk32", CLK_SET_RATE_PARENT,
	 APBC_RTC, 0x83, 0x83, 0x0, MMP_CLK_GATE_NEED_DELAY, NULL},
	{PXA988_CLK_TWSI0, "twsi0_clk", "twsi0_div", CLK_SET_RATE_PARENT,
	 APBC_TWSI0, 0x3, 0x3, 0x0, 0, &twsi0_lock},
	{PXA988_CLK_KPC, "kpc_clk", "clk32", CLK_SET_RATE_PARENT,
	 APBC_KPC, 0x3, 0x3, 0x0, MMP_CLK_GATE_NEED_DELAY, NULL},
	{PXA988_CLK_TIMER0, "timer0_clk", "timer0_mux",
	 CLK_SET_RATE_PARENT | CLK_IS_CRITICAL,
	 APBC_TIMER0, 0x3, 0x3, 0x0, 0, &timer0_lock},
	{PXA988_CLK_THERMAL, "thermal_clk", NULL, 0,
	 APBC_DROTS, 0x3, 0x3, 0x0, 0, NULL},
	{PXA988_CLK_TWSI1, "twsi1_clk", "twsi1_div", CLK_SET_RATE_PARENT,
	 APBC_TWSI1, 0x3, 0x3, 0x0, 0, &twsi1_lock},
};

static struct mmp_param_gate_clk apbc_gate_no_reset_clks[] = {
	{PXA988_CLK_PWM0, "pwm0_clk", "pwm01_apb_share", CLK_SET_RATE_PARENT,
	 APBC_PWM0, 0x2, 0x2, 0x0, 0, &pwm0_lock},
	{PXA988_CLK_PWM2, "pwm2_clk", "pwm23_apb_share", CLK_SET_RATE_PARENT,
	 APBC_PWM2, 0x2, 0x2, 0x0, 0, &pwm2_lock},
};

static void __init pxa988_apbc_reset_init(struct device_node *np,
					  struct pxa988_apbc_clk_unit *pxa_unit)
{
	struct mmp_clk_reset_cell *cells;
	int nr_cells = ARRAY_SIZE(apbc_gate_clks);
	int i;

	cells = kcalloc(nr_cells, sizeof(*cells), GFP_KERNEL);
	if (!cells)
		return;

	for (i = 0; i < nr_cells; i++) {
		cells[i].clk_id = apbc_gate_clks[i].id;
		cells[i].reg = pxa_unit->base + apbc_gate_clks[i].offset;
		cells[i].bits = BIT(2);
		cells[i].flags = 0;
		cells[i].lock = apbc_gate_clks[i].lock;
	}

	mmp_clk_reset_register(np, cells, nr_cells);
}

static void __init pxa988_apbc_clk_init(struct device_node *np)
{
	struct pxa988_apbc_clk_unit *pxa_unit;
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
	mmp_clk_init(np, unit, APBC_NR_CLKS);

	mmp_clk_register_gate(NULL, "pwm01_apb_share", "pll1_d48",
			      CLK_SET_RATE_PARENT,
			      pxa_unit->base + APBC_PWM0,
			      0x5, 0x1, 0x0, 0, &pwm0_lock);
	mmp_clk_register_gate(NULL, "pwm23_apb_share", "pll1_d48",
			      CLK_SET_RATE_PARENT,
			      pxa_unit->base + APBC_PWM2,
			      0x5, 0x1, 0x0, 0, &pwm2_lock);

	clk_hw_register_divider_table(NULL, "twsi0_div", "pll1_624",
				      CLK_SET_RATE_PARENT,
				      pxa_unit->base + APBC_TWSI0,
				      4, 3, 0, twsi_div_table, &twsi0_lock);
	clk_hw_register_divider_table(NULL, "twsi1_div", "pll1_624",
				      CLK_SET_RATE_PARENT,
				      pxa_unit->base + APBC_TWSI1,
				      4, 3, 0, twsi_div_table, &twsi1_lock);

	mmp_register_mux_clks(unit, apbc_mux_clks, pxa_unit->base,
			      ARRAY_SIZE(apbc_mux_clks));
	mmp_register_gate_clks(unit, apbc_gate_clks, pxa_unit->base,
			       ARRAY_SIZE(apbc_gate_clks));
	mmp_register_gate_clks(unit, apbc_gate_no_reset_clks, pxa_unit->base,
			       ARRAY_SIZE(apbc_gate_no_reset_clks));

	pxa988_apbc_reset_init(np, pxa_unit);
}
CLK_OF_DECLARE(pxa988_apbc, "marvell,pxa988-apbc", pxa988_apbc_clk_init);
