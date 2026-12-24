/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/of.h>
#include <linux/reboot.h>

extern void mmp_timer_init(int irq, unsigned long rate);

extern void __init mmp_map_io(void);
extern void __init mmp2_map_io(void);

/* True when booted by OP-TEE, with Linux in the Non-secure world. */
static inline bool pxa988_has_optee(void)
{
	struct device_node *np = of_find_node_by_path("/firmware/optee");

	of_node_put(np);
	return np;
}
