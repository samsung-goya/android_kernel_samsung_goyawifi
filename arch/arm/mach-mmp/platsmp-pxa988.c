// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 SMP support
 */

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/smp.h>
#include <linux/soc/mmp/pxa988-pm.h>

#include <asm/cacheflush.h>
#include <asm/cp15.h>
#include <asm/smp_plat.h>
#include <asm/smp_scu.h>

#include "common.h"

#define APMU_CC2_AP			0x100
#define APMU_COREn_WAKEUP_CTL(n)	(0x12c + 4 * (n))
#define CIU_WARM_RESET_VECTOR		0x0d8

#define PXA988_CPU_CORE_RST(n)		BIT(4 * (n) + 16)
#define PXA988_CPU_DBG_RST(n)		BIT(4 * (n) + 18)
#define PXA988_CPU_WDOG_RST(n)		BIT(4 * (n) + 19)

static void __iomem *scu_base;
static void __iomem *apmu_base;
static void __iomem *ciu_base;

static void pxa988_set_core_reset(unsigned int cpu, bool reset)
{
	u32 mask = PXA988_CPU_CORE_RST(cpu) | PXA988_CPU_DBG_RST(cpu) |
		   PXA988_CPU_WDOG_RST(cpu);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&pxa988_cc2_lock, flags);
	val = readl_relaxed(apmu_base + APMU_CC2_AP);
	val = reset ? val | mask : val & ~mask;
	writel_relaxed(val, apmu_base + APMU_CC2_AP);
	raw_spin_unlock_irqrestore(&pxa988_cc2_lock, flags);
}

#ifdef CONFIG_HOTPLUG_CPU
static int pxa988_cpu_kill(unsigned int cpu)
{
	unsigned int retries = 1000;

	if (!scu_base || !apmu_base)
		return 0;

	/* Wait until its cache is clean and no longer coherent. */
	while (scu_get_cpu_power_mode(scu_base, cpu) != SCU_PM_POWEROFF) {
		if (!--retries)
			return 0;
		udelay(10);
	}

	pxa988_set_core_reset(cpu, true);

	return 1;
}

static void pxa988_cpu_die(unsigned int cpu)
{
	/* This can be reset as soon as the SCU says it is off. */
	v7_exit_coherency_flush(louis);
	if (scu_base)
		scu_power_mode(scu_base, SCU_PM_POWEROFF);

	for (;;)
		wfi();
}
#endif

static void __init pxa988_smp_prepare_cpus(unsigned int max_cpus)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "arm,cortex-a9-scu");
	if (np) {
		scu_base = of_iomap(np, 0);
		of_node_put(np);
	}
	if (scu_base)
		scu_enable(scu_base);

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-apmu");
	if (np) {
		apmu_base = of_iomap(np, 0);
		of_node_put(np);
	}

	ciu_base = ioremap(0xd4282c00, SZ_4K);
}

static int pxa988_boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	if (!apmu_base || !ciu_base)
		return -ENODEV;

	if (scu_base)
		scu_cpu_power_enable(scu_base, cpu);

	if (pxa988_get_reset_entry_phys()) {
		pxa988_set_reset_handler(cpu, __pa_symbol(secondary_startup));
		writel_relaxed(pxa988_get_reset_entry_phys(),
			       ciu_base + CIU_WARM_RESET_VECTOR);
	} else {
		writel_relaxed(__pa_symbol(secondary_startup),
			       ciu_base + CIU_WARM_RESET_VECTOR);
	}
	dsb(sy);

	/* Release secondary core from reset (PXA988 4-bit stride) */
	pxa988_set_core_reset(cpu, false);
	dsb(sy);

	/* Wake secondary core via APMU wakeup control + IPI + SEV */
	writel_relaxed(BIT(cpu), apmu_base + APMU_COREn_WAKEUP_CTL(0));
	arch_send_wakeup_ipi_mask(cpumask_of(cpu));
	dsb_sev();

	return 0;
}

static const struct smp_operations pxa988_smp_ops __initconst = {
	.smp_prepare_cpus	= pxa988_smp_prepare_cpus,
	.smp_boot_secondary	= pxa988_boot_secondary,
#ifdef CONFIG_HOTPLUG_CPU
	.cpu_kill		= pxa988_cpu_kill,
	.cpu_die		= pxa988_cpu_die,
#endif
};
CPU_METHOD_OF_DECLARE(pxa988_smp, "marvell,pxa988-smp", &pxa988_smp_ops);
