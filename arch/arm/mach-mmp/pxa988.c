// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 SoC support
 */

#include <linux/bits.h>
#include <linux/clocksource.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_clk.h>
#include <asm/mach/arch.h>

#include "addr-map.h"
#include "common.h"

#define APBC_MMPX_TIMER0	APBC_REG(0x034)
#define APBC_APBCLK		BIT(0)
#define APBC_FNCLK		BIT(1)
#define APBC_RST		BIT(2)
#define APBC_FNCLKSEL(x)	(((x) & 0x7) << 4)

static void __init pxa988_init_time(void)
{
	/*
	 * Ensure APB Timer 0 is clocked at 3.25 MHz (FNCLKSEL=3) before
	 * the full PXA988 APBC clock driver is registered.
	 */
	writel_relaxed(APBC_APBCLK | APBC_RST, APBC_MMPX_TIMER0);
	writel_relaxed(APBC_APBCLK | APBC_FNCLK | APBC_FNCLKSEL(3),
		       APBC_MMPX_TIMER0);

	of_clk_init(NULL);
	timer_probe();
}

static const char *const pxa988_dt_board_compat[] __initconst = {
	"marvell,pxa988",
	"marvell,pxa986",
	NULL,
};

DT_MACHINE_START(PXA988_DT, "Marvell PXA988/PXA986 (Device Tree)")
	.map_io		= mmp_map_io,
	.init_time	= pxa988_init_time,
	.l2c_aux_val	= 0x30800000,
	.l2c_aux_mask	= 0xfe7fffff,
	.dt_compat	= pxa988_dt_board_compat,
MACHINE_END
