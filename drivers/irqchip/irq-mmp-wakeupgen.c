// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 ICU wakeupgen initialization
 *
 * Masks legacy ICU IRQ/FIQ outputs to CPU0 and CPU1 so the ARM GIC
 * handles all active-mode interrupt delivery without interference.
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/irqchip.h>
#include <linux/of.h>
#include <linux/of_address.h>

#define ICU_NR_IRQS_DEFAULT	64
#define ICU_GBL_MASK_CPU0	0x114
#define ICU_GBL_MASK_CPU1	0x144
#define ICU_GBL_MASK_IRQ_FIQ	0x3

static int __init pxa988_wakeupgen_init(struct device_node *node,
					struct device_node *parent)
{
	void __iomem *base;
	u32 nr_irqs = ICU_NR_IRQS_DEFAULT;
	u32 i;

	base = of_iomap(node, 0);
	if (!base) {
		pr_err("%pOF: failed to map ICU wakeupgen registers\n", node);
		return -ENOMEM;
	}

	of_property_read_u32(node, "mrvl,intc-nr-irqs", &nr_irqs);

	/* Mask all per-interrupt legacy ICU routes (priority 0 = masked) */
	for (i = 0; i < nr_irqs; i++)
		writel_relaxed(0, base + (i << 2));

	/* Disable global legacy ICU IRQ/FIQ outputs for CPU0 and CPU1 */
	writel_relaxed(ICU_GBL_MASK_IRQ_FIQ, base + ICU_GBL_MASK_CPU0);
	writel_relaxed(ICU_GBL_MASK_IRQ_FIQ, base + ICU_GBL_MASK_CPU1);

	pr_info("pxa988-wakeupgen: masked %u legacy ICU lines\n", nr_irqs);
	return 0;
}

IRQCHIP_DECLARE(pxa988_wakeupgen, "marvell,pxa988-wakeupgen",
		pxa988_wakeupgen_init);
