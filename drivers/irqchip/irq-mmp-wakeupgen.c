// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 ICU wakeupgen hierarchical interrupt controller
 *
 * Sits between peripheral SPI lines and the ARM GIC. In active mode, legacy
 * ICU global IRQ/FIQ outputs to CPU0/CPU1 are masked so the GIC handles all
 * interrupt delivery directly, while ICU per-IRQ enable/affinity registers
 * stay mirrored to allow hardware wakeup from low-power idle and suspend.
 */

#include <linux/bits.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/soc/mmp/pxa988-pm.h>
#include <linux/spinlock.h>
#include <linux/syscore_ops.h>

#define ICU_NR_IRQS_DEFAULT	64
#define ICU_GBL_MASK_CPU0	0x114
#define ICU_GBL_MASK_CPU1	0x144
#define ICU_GBL_MASK_IRQ_FIQ	0x3

#define ICU_INT_CONF_PRIO_MASK	GENMASK(3, 0)
#define ICU_INT_CONF_IRQ_FIQ	BIT(4)
#define ICU_INT_CONF_AP_SHIFT	6
#define ICU_INT_CONF_AP_MASK	GENMASK(7, 6)
#define ICU_INT_CONF_CPU0_MASKED (ICU_INT_CONF_IRQ_FIQ | BIT(ICU_INT_CONF_AP_SHIFT))
#define ICU_INT_CONF_EDGE_WAKE	(ICU_INT_CONF_IRQ_FIQ | BIT(ICU_INT_CONF_AP_SHIFT) | 1)

/* PXA988 GIC SPI numbers mapped to MPMU wakeup ports */
#define PXA988_SPI_PMIC		4
#define PXA988_SPI_RTC_ALARM	6
#define PXA988_SPI_AP_TIMER1	13
#define PXA988_SPI_AP_TIMER2_3	14
#define PXA988_SPI_MMC		39
#define PXA988_SPI_USB1		44
#define PXA988_SPI_GPIO_AP	49
#define PXA988_SPI_EDGE_WAKEUP	50

#define MPMU_APCR_OFFSET	0x1000
#define MPMU_AWUCRM_OFFSET	0x104c

struct pxa988_wakeupgen {
	void __iomem *base;
	void __iomem *mpmu_base;
	u32 nr_irqs;
	u64 wake_mask;
	u32 saved_conf[ICU_NR_IRQS_DEFAULT];
	bool edge_wake_enabled;
	raw_spinlock_t lock;
};

static struct pxa988_wakeupgen wakeupgen_data;

DEFINE_RAW_SPINLOCK(pxa988_mpmu_lock);

static void pxa988_wakeupgen_update_mpmu(struct pxa988_wakeupgen *wg,
					   u32 hwirq, bool on)
{
	u32 awucrm = 0;
	u32 slpwp = 0;
	u32 val;

	if (!wg->mpmu_base)
		return;

	switch (hwirq) {
	case PXA988_SPI_PMIC:
		awucrm = PXA988_PMUM_WAKEUP7;
		slpwp = PXA988_PMUM_SLPWP7;
		break;
	case PXA988_SPI_RTC_ALARM:
		awucrm = PXA988_PMUM_WAKEUP4 | PXA988_PMUM_RTC_ALARM;
		slpwp = PXA988_PMUM_SLPWP4;
		break;
	case PXA988_SPI_AP_TIMER1:
		awucrm = PXA988_PMUM_WAKEUP4 | PXA988_PMUM_AP1_TIMER_1;
		slpwp = PXA988_PMUM_SLPWP4;
		break;
	case PXA988_SPI_AP_TIMER2_3:
		awucrm = PXA988_PMUM_WAKEUP4 | PXA988_PMUM_AP1_TIMER_2 |
			 PXA988_PMUM_AP1_TIMER_3;
		slpwp = PXA988_PMUM_SLPWP4;
		break;
	case PXA988_SPI_MMC:
		awucrm = PXA988_PMUM_WAKEUP6 | PXA988_PMUM_SDH_23 |
			 PXA988_PMUM_SQU_SDH1;
		slpwp = PXA988_PMUM_SLPWP6;
		break;
	case PXA988_SPI_USB1:
		awucrm = PXA988_PMUM_WAKEUP5;
		slpwp = PXA988_PMUM_SLPWP5;
		break;
	case PXA988_SPI_GPIO_AP:
	case PXA988_SPI_EDGE_WAKEUP:
		awucrm = PXA988_PMUM_WAKEUP2;
		slpwp = PXA988_PMUM_SLPWP2;
		break;
	default:
		return;
	}

	raw_spin_lock(&pxa988_mpmu_lock);

	if (awucrm) {
		val = readl_relaxed(wg->mpmu_base + MPMU_AWUCRM_OFFSET);
		if (on)
			val |= awucrm;
		else
			val &= ~awucrm;
		writel_relaxed(val, wg->mpmu_base + MPMU_AWUCRM_OFFSET);
	}

	if (slpwp) {
		val = readl_relaxed(wg->mpmu_base + MPMU_APCR_OFFSET);
		if (on)
			val &= ~slpwp;
		else
			val |= slpwp;
		writel_relaxed(val, wg->mpmu_base + MPMU_APCR_OFFSET);
	}

	raw_spin_unlock(&pxa988_mpmu_lock);
}

void pxa988_wakeupgen_set_edge_wake(bool enable)
{
	struct pxa988_wakeupgen *wg = &wakeupgen_data;
	unsigned long flags;

	if (!wg->base)
		return;

	raw_spin_lock_irqsave(&wg->lock, flags);
	wg->edge_wake_enabled = enable;
	writel_relaxed(enable ? ICU_INT_CONF_EDGE_WAKE : 0,
		       wg->base + (PXA988_SPI_EDGE_WAKEUP << 2));
	pxa988_wakeupgen_update_mpmu(wg, PXA988_SPI_EDGE_WAKEUP, enable);
	raw_spin_unlock_irqrestore(&wg->lock, flags);
}

void __iomem *pxa988_wakeupgen_get_base(void)
{
	return wakeupgen_data.base;
}

void pxa988_wakeupgen_set_mpmu(void __iomem *mpmu_base)
{
	struct pxa988_wakeupgen *wg = &wakeupgen_data;
	unsigned long flags;
	unsigned int i;

	raw_spin_lock_irqsave(&wg->lock, flags);
	wg->mpmu_base = mpmu_base;
	for (i = 0; i < wg->nr_irqs; i++) {
		if (wg->wake_mask & BIT_ULL(i))
			pxa988_wakeupgen_update_mpmu(wg, i, true);
	}
	raw_spin_unlock_irqrestore(&wg->lock, flags);
}

static void pxa988_wakeupgen_mask(struct irq_data *d)
{
	struct pxa988_wakeupgen *wg = d->chip_data;
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&wg->lock, flags);
	val = readl_relaxed(wg->base + (d->hwirq << 2));
	val &= ~ICU_INT_CONF_PRIO_MASK;
	writel_relaxed(val, wg->base + (d->hwirq << 2));
	raw_spin_unlock_irqrestore(&wg->lock, flags);

	irq_chip_mask_parent(d);
}

static void pxa988_wakeupgen_unmask(struct irq_data *d)
{
	struct pxa988_wakeupgen *wg = d->chip_data;
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&wg->lock, flags);
	val = readl_relaxed(wg->base + (d->hwirq << 2));
	val &= ~ICU_INT_CONF_PRIO_MASK;
	val |= 1;
	writel_relaxed(val, wg->base + (d->hwirq << 2));
	raw_spin_unlock_irqrestore(&wg->lock, flags);

	irq_chip_unmask_parent(d);
}

static int pxa988_wakeupgen_set_wake(struct irq_data *d, unsigned int on)
{
	struct pxa988_wakeupgen *wg = d->chip_data;
	unsigned long flags;

	if (d->hwirq >= ICU_NR_IRQS_DEFAULT)
		return -EINVAL;

	raw_spin_lock_irqsave(&wg->lock, flags);
	if (on)
		wg->wake_mask |= BIT_ULL(d->hwirq);
	else
		wg->wake_mask &= ~BIT_ULL(d->hwirq);
	pxa988_wakeupgen_update_mpmu(wg, d->hwirq, on);
	raw_spin_unlock_irqrestore(&wg->lock, flags);

	return 0;
}

#ifdef CONFIG_SMP
static int pxa988_wakeupgen_set_affinity(struct irq_data *d,
					 const struct cpumask *mask, bool force)
{
	struct pxa988_wakeupgen *wg = d->chip_data;
	unsigned int cpu = cpumask_first(mask);
	unsigned long flags;
	u32 val;

	if (cpu < 2) {
		raw_spin_lock_irqsave(&wg->lock, flags);
		val = readl_relaxed(wg->base + (d->hwirq << 2));
		val &= ~ICU_INT_CONF_AP_MASK;
		val |= BIT(ICU_INT_CONF_AP_SHIFT + cpu);
		writel_relaxed(val, wg->base + (d->hwirq << 2));
		raw_spin_unlock_irqrestore(&wg->lock, flags);
	}

	return irq_chip_set_affinity_parent(d, mask, force);
}
#endif

static struct irq_chip pxa988_wakeupgen_chip = {
	.name			= "pxa988-wakeupgen",
	.irq_eoi		= irq_chip_eoi_parent,
	.irq_mask		= pxa988_wakeupgen_mask,
	.irq_unmask		= pxa988_wakeupgen_unmask,
	.irq_set_wake		= pxa988_wakeupgen_set_wake,
	.irq_retrigger		= irq_chip_retrigger_hierarchy,
	.irq_set_type		= irq_chip_set_type_parent,
#ifdef CONFIG_SMP
	.irq_set_affinity	= pxa988_wakeupgen_set_affinity,
#endif
};

static int pxa988_wakeupgen_translate(struct irq_domain *d,
				      struct irq_fwspec *fwspec,
				      unsigned long *hwirq,
				      unsigned int *type)
{
	if (!is_of_node(fwspec->fwnode))
		return -EINVAL;

	if (fwspec->param_count != 3)
		return -EINVAL;

	/* Only GIC SPI interrupts (cell 0 == 0) route through ICU wakeupgen */
	if (fwspec->param[0] != 0)
		return -EINVAL;

	*hwirq = fwspec->param[1];
	*type = fwspec->param[2];
	return 0;
}

static int pxa988_wakeupgen_alloc(struct irq_domain *domain,
				  unsigned int virq, unsigned int nr_irqs,
				  void *data)
{
	struct irq_fwspec *fwspec = data;
	struct irq_fwspec parent_fwspec;
	irq_hw_number_t hwirq;
	unsigned int type;
	int ret, i;

	ret = pxa988_wakeupgen_translate(domain, fwspec, &hwirq, &type);
	if (ret)
		return ret;

	if (hwirq >= wakeupgen_data.nr_irqs)
		return -EINVAL;

	for (i = 0; i < nr_irqs; i++)
		irq_domain_set_hwirq_and_chip(domain, virq + i, hwirq + i,
					      &pxa988_wakeupgen_chip,
					      &wakeupgen_data);

	parent_fwspec = *fwspec;
	parent_fwspec.fwnode = domain->parent->fwnode;
	return irq_domain_alloc_irqs_parent(domain, virq, nr_irqs,
					    &parent_fwspec);
}

static const struct irq_domain_ops pxa988_wakeupgen_domain_ops = {
	.translate	= pxa988_wakeupgen_translate,
	.alloc		= pxa988_wakeupgen_alloc,
	.free		= irq_domain_free_irqs_common,
};

#ifdef CONFIG_PM_SLEEP
static int pxa988_wakeupgen_suspend(void *data)
{
	struct pxa988_wakeupgen *wg = data;
	unsigned int i;
	u32 val;

	for (i = 0; i < wg->nr_irqs; i++) {
		val = readl_relaxed(wg->base + (i << 2));
		wg->saved_conf[i] = val;

		if (wg->wake_mask & BIT_ULL(i)) {
			val &= ~ICU_INT_CONF_AP_MASK;
			val |= ICU_INT_CONF_EDGE_WAKE;
		} else if (i == PXA988_SPI_EDGE_WAKEUP && wg->edge_wake_enabled) {
			val = ICU_INT_CONF_EDGE_WAKE;
		} else {
			val &= ~ICU_INT_CONF_PRIO_MASK;
		}
		writel_relaxed(val, wg->base + (i << 2));
	}

	return 0;
}

static void pxa988_wakeupgen_resume(void *data)
{
	struct pxa988_wakeupgen *wg = data;
	unsigned int i;

	for (i = 0; i < wg->nr_irqs; i++)
		writel_relaxed(wg->saved_conf[i], wg->base + (i << 2));
}

static const struct syscore_ops pxa988_wakeupgen_syscore_ops = {
	.suspend	= pxa988_wakeupgen_suspend,
	.resume		= pxa988_wakeupgen_resume,
};

static struct syscore pxa988_wakeupgen_syscore = {
	.ops = &pxa988_wakeupgen_syscore_ops,
	.data = &wakeupgen_data,
};
#endif

static int __init pxa988_wakeupgen_init(struct device_node *node,
					struct device_node *parent)
{
	struct irq_domain *parent_domain, *domain;
	u32 nr_irqs = ICU_NR_IRQS_DEFAULT;
	u32 i;

	wakeupgen_data.base = of_iomap(node, 0);
	if (!wakeupgen_data.base) {
		pr_err("%pOF: failed to map ICU wakeupgen registers\n", node);
		return -ENOMEM;
	}

	of_property_read_u32(node, "mrvl,intc-nr-irqs", &nr_irqs);
	if (nr_irqs > ICU_NR_IRQS_DEFAULT)
		nr_irqs = ICU_NR_IRQS_DEFAULT;

	wakeupgen_data.nr_irqs = nr_irqs;
	raw_spin_lock_init(&wakeupgen_data.lock);

	/* Route all lines to CPU0 in IRQ mode, masked (priority 0) by default */
	for (i = 0; i < nr_irqs; i++)
		writel_relaxed(ICU_INT_CONF_CPU0_MASKED,
			       wakeupgen_data.base + (i << 2));

	/* Disable global legacy ICU IRQ/FIQ outputs for CPU0 and CPU1 */
	writel_relaxed(ICU_GBL_MASK_IRQ_FIQ,
		       wakeupgen_data.base + ICU_GBL_MASK_CPU0);
	writel_relaxed(ICU_GBL_MASK_IRQ_FIQ,
		       wakeupgen_data.base + ICU_GBL_MASK_CPU1);

	if (parent) {
		parent_domain = irq_find_host(parent);
		if (!parent_domain) {
			pr_err("%pOF: unable to find parent GIC domain\n", node);
			return -ENXIO;
		}

		domain = irq_domain_create_hierarchy(parent_domain, 0, nr_irqs,
						     of_fwnode_handle(node),
						     &pxa988_wakeupgen_domain_ops,
						     &wakeupgen_data);
		if (!domain) {
			pr_err("%pOF: failed to create wakeupgen irq domain\n",
			       node);
			return -ENOMEM;
		}
	}

#ifdef CONFIG_PM_SLEEP
	register_syscore(&pxa988_wakeupgen_syscore);
#endif

	pr_info("pxa988-wakeupgen: initialized %u ICU wakeup lines\n", nr_irqs);
	return 0;
}

IRQCHIP_DECLARE(pxa988_wakeupgen, "marvell,pxa988-wakeupgen",
		pxa988_wakeupgen_init);
