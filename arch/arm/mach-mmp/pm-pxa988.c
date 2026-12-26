// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 CPUidle (C1/C2/D1p/D1), s2idle & Suspend-to-RAM (D1/D2)
 */

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/delay.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/arm-gic.h>
#include <linux/irqdomain.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/psci.h>
#include <linux/smp.h>
#include <linux/soc/mmp/pxa988-pm.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/tick.h>

#include <asm/cacheflush.h>
#include <asm/cp15.h>
#include <asm/cpuidle.h>
#include <asm/hardware/cache-l2x0.h>
#include <asm/outercache.h>
#include <asm/proc-fns.h>
#include <asm/smp_scu.h>
#include <asm/suspend.h>
#include <asm/tlbflush.h>

#include <trace/events/ipi.h>

#include "common.h"

/* APMU register offsets (base 0xd4282800) */
#define APMU_DSI1_CLK_RES_CTRL		0x044
#define APMU_DISP_CLK_RES_CTRL		0x04c
#define APMU_CCIC0_CLK_RES_CTRL		0x050
#define APMU_SDH0_CLK_RES_CTRL		0x054
#define APMU_SDH1_CLK_RES_CTRL		0x058
#define APMU_USB_CLK_RES_CTRL		0x05c
#define APMU_WAKE_CLR			0x07c
#define APMU_PWR_STBL_TIMER		0x084
#define APMU_CORE_STATUS		0x090
#define APMU_VPU_CLK_RES_CTRL		0x0a4
#define APMU_GC_CLK_RES_CTRL		0x0cc
#define APMU_SDH2_CLK_RES_CTRL		0x0e0
#define APMU_MP_CFG1			0x0e4
#define APMU_GC2D_CLK_RES_CTRL		0x0f4
#define APMU_MP_CFG0			0x120
#define APMU_CORE0_IDLE			0x124
#define APMU_CORE1_IDLE			0x128
#define APMU_CORE0_WAKEUP		0x12c
#define APMU_COREn_WAKEUP_CTL(cpu)	(APMU_CORE0_WAKEUP + 4 * ((cpu) & 0x3))
#define APMU_WAKEUP_CORE(cpu)		BIT((cpu) & 0x3)

#define APMU_CORE_STATUS_IDLE(cpu)	BIT(4 + 3 * (cpu))

#define APMU_WAKE_CLR_SD1		BIT(0)
#define APMU_WAKE_CLR_SD2		BIT(1)
#define APMU_WAKE_CLR_SD3		BIT(2)

#define PMUA_CORE_IDLE			BIT(0)
#define PMUA_CORE_POWER_DOWN		BIT(1)
#define PMUA_CORE_L1_SRAM_POWER_DOWN	BIT(2)
#define PMUA_GIC_IRQ_GLOBAL_MASK	BIT(3)
#define PMUA_GIC_FIQ_GLOBAL_MASK	BIT(4)

#define PMUA_MP_IDLE			BIT(0)
#define PMUA_MP_POWER_DOWN		BIT(1)
#define PMUA_MP_L2_SRAM_POWER_DOWN	BIT(2)
#define PMUA_MP_SCU_SRAM_POWER_DOWN	BIT(3)
#define PMUA_MP_MASK_CLK_OFF		BIT(11)

/* APBC register offsets (base 0xd4015000) */
#define APBC_UART0_CLK_RST		0x000
#define APBC_UART1_CLK_RST		0x004
#define APBC_TWSI0_CLK_RST		0x02c
#define APBC_TWSI1_CLK_RST		0x060
#define APBC_FNCLK_EN			BIT(1)

/* TWSI2 (PMIC bus) status register */
#define TWSI_ISR			0x18
#define TWSI_ISR_UB			BIT(2)

/* MPMU register offsets (base 0xd4050000) */
#define MPMU_APCR			0x1000
#define MPMU_AWUCRS			0x1048
#define MPMU_AWUCRM			0x104c

/* How long CPU0 waits for CPU1 to power down, and between wake requests */
#define PXA988_CORE_OFF_US		1000
#define PXA988_REPOKE_US		50
#define PXA988_WAKE_US			2000

/* ICU global mask register offsets */
#define ICU_GBL_MASK_CPU0		0x114
#define ICU_GBL_MASK_CPU1		0x144
#define ICU_GBL_MASK_IRQ_FIQ		0x3

/* SCU control register offset */
#define SCU_CTRL_OFFSET			0x00
#define SCU_CTRL_STANDBY_EN		BIT(5)

/* APMU peripheral active clock gate masks (matching clk-pxa988-apmu.c) */
#define APMU_DISP_EN_MASK		(BIT(3) | BIT(4) | BIT(5))
#define APMU_DSI1_EN_MASK		(BIT(2) | BIT(5))
#define APMU_USB_EN_MASK		BIT(3)
#define APMU_SDH_EN_MASK		(BIT(1) | BIT(4))
#define APMU_GC_EN_MASK			(BIT(2) | BIT(3) | BIT(4))
#define APMU_VPU_EN_MASK		(BIT(3) | BIT(4) | BIT(5))
#define APMU_CCIC0_EN_MASK		(BIT(3) | BIT(4))

/* MFPR edge detection bits (base 0xd401e000) */
#define MFPR_EDGE_RISE			BIT(4)
#define MFPR_EDGE_FALL			BIT(5)
#define MFPR_EDGE_CLEAR			BIT(6)
#define PXA988_MAX_EDGE_GPIOS		128

#define PXA988_ALL_WAKEUP_PORTS		\
	(PXA988_PMUM_SLPWP0 | PXA988_PMUM_SLPWP1 | PXA988_PMUM_SLPWP2 | \
	 PXA988_PMUM_SLPWP3 | PXA988_PMUM_SLPWP4 | PXA988_PMUM_SLPWP5 | \
	 PXA988_PMUM_SLPWP6 | PXA988_PMUM_SLPWP7)

#define PXA988_AP_WAKEUP_SOURCES	\
	(PXA988_PMUM_AP_ASYNC_INT | PXA988_PMUM_AP_FULL_IDLE | \
	 PXA988_PMUM_SQU_SDH1 | PXA988_PMUM_SDH_23 | PXA988_PMUM_KEYPRESS | \
	 PXA988_PMUM_WDT | PXA988_PMUM_RTC_ALARM | \
	 PXA988_PMUM_AP1_TIMER_1 | PXA988_PMUM_AP1_TIMER_2 | \
	 PXA988_PMUM_AP2_TIMER_1 | PXA988_PMUM_AP2_TIMER_2 | \
	 PXA988_PMUM_WAKEUP7 | PXA988_PMUM_WAKEUP6 | PXA988_PMUM_WAKEUP5 | \
	 PXA988_PMUM_WAKEUP4 | PXA988_PMUM_WAKEUP3 | PXA988_PMUM_WAKEUP2)

enum pxa988_lpm_state {
	LPM_C1 = 0,
	LPM_C2,
	LPM_D1P,
	LPM_D1,
	LPM_D2_UDR,
};

extern void pxa988_cpu_reset_entry(void);
extern void pxa988_cpu_resume(void);
extern u32 pxa988_reset_handlers[2];
extern u32 pxa988_l2_retained;
extern u32 pxa988_resume_lock_phys;
extern u32 pxa988_l2x0_regs_phys;

static void __iomem *apmu_base;
static void __iomem *apbc_base;
static void __iomem *mpmu_base;
static void __iomem *twsi2_base;
static void __iomem *scu_base;
static void __iomem *gic_dist_base;
static void __iomem *edge_wake_base;
static void __iomem *mfpr_base;
static resource_size_t edge_wake_size;
static DECLARE_BITMAP(edge_wake_gpios, PXA988_MAX_EDGE_GPIOS);
static u32 saved_mfpr[PXA988_MAX_EDGE_GPIOS];
static bool mfpr_edge_armed;

static void __iomem *core_idle_reg[2];
static void __iomem *mp_cfg_reg[2];
static const u32 icu_gbl_mask_off[2] = { ICU_GBL_MASK_CPU0, ICU_GBL_MASK_CPU1 };

static atomic_t pxa988_c2_disabled = ATOMIC_INIT(0);
static DEFINE_RAW_SPINLOCK(pxa988_lpm_lock);
static bool cpu_going_down[2];
/* Counts the returns from pxa988_power_down() */
static unsigned int cpu_wakes[2];
static bool cpu_done[2];
static atomic_t pxa988_exit_barrier;
static u32 saved_apcr;
static u32 saved_awucrm;
static bool optee;

static inline void pxa988_clean_var(void *addr, size_t size)
{
	__cpuc_flush_dcache_area(addr, size);
	outer_clean_range(__pa(addr), __pa(addr) + size);
}

void pxa988_set_reset_handler(unsigned int cpu, u32 phys_addr)
{
	if (cpu >= ARRAY_SIZE(pxa988_reset_handlers))
		return;

	pxa988_reset_handlers[cpu] = phys_addr;
	dsb(sy);
	pxa988_clean_var(&pxa988_reset_handlers[cpu], sizeof(u32));
}

u32 pxa988_get_reset_entry_phys(void)
{
	return __pa(pxa988_cpu_reset_entry);
}

/* The lock that pxa988_cpu_resume() takes, in memory the kernel never maps. */
static int __init pxa988_init_resume_lock(void)
{
	struct device_node *np;
	struct resource res;
	void __iomem *lock;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-pm-memory");
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return ret;

	lock = ioremap(res.start, sizeof(u32));
	if (!lock)
		return -ENOMEM;
	/* RAM survives a warm reset. */
	writel(0, lock);
	iounmap(lock);

	pxa988_resume_lock_phys = res.start;
	pxa988_clean_var(&pxa988_resume_lock_phys, sizeof(u32));

	return 0;
}

static void pxa988_c2_nop(void *info)
{
}

void pxa988_c2_disable(void)
{
	atomic_inc(&pxa988_c2_disabled);
	/* Always: an earlier caller may not have got this far yet. */
	smp_call_function(pxa988_c2_nop, NULL, 1);
}
EXPORT_SYMBOL_GPL(pxa988_c2_disable);

void pxa988_c2_enable(void)
{
	atomic_dec(&pxa988_c2_disabled);
}
EXPORT_SYMBOL_GPL(pxa988_c2_enable);

static int pxa988_gpio_to_mfpr_off(unsigned int gpio)
{
	if (gpio <= 54)
		return 0x00dc + gpio * 4;
	if (gpio >= 67 && gpio <= 98)
		return 0x01b8 + (gpio - 67) * 4;
	if (gpio >= 123 && gpio <= 124)
		return 0x00cc + (gpio - 123) * 4;
	return -EINVAL;
}

void pxa988_edge_wake_set_gpio(unsigned int gpio, bool on)
{
	if (gpio >= PXA988_MAX_EDGE_GPIOS)
		return;

	if (on)
		set_bit(gpio, edge_wake_gpios);
	else
		clear_bit(gpio, edge_wake_gpios);
}
EXPORT_SYMBOL_GPL(pxa988_edge_wake_set_gpio);

static void pxa988_arm_mfpr_edge_wake(void)
{
	unsigned int gpio;

	if (!mfpr_base || bitmap_empty(edge_wake_gpios, PXA988_MAX_EDGE_GPIOS))
		return;

	for_each_set_bit(gpio, edge_wake_gpios, PXA988_MAX_EDGE_GPIOS) {
		int off = pxa988_gpio_to_mfpr_off(gpio);
		u32 val;

		if (off < 0)
			continue;

		val = readl_relaxed(mfpr_base + off);
		saved_mfpr[gpio] = val;
		val &= ~MFPR_EDGE_CLEAR;
		val |= MFPR_EDGE_RISE | MFPR_EDGE_FALL;
		writel_relaxed(val, mfpr_base + off);
	}
	mfpr_edge_armed = true;
}

static void pxa988_disarm_mfpr_edge_wake(void)
{
	unsigned int gpio;

	if (!mfpr_base || !mfpr_edge_armed)
		return;

	for_each_set_bit(gpio, edge_wake_gpios, PXA988_MAX_EDGE_GPIOS) {
		int off = pxa988_gpio_to_mfpr_off(gpio);

		if (off < 0)
			continue;

		/* Clear latched edge first, then restore original MFPR */
		writel_relaxed(saved_mfpr[gpio] | MFPR_EDGE_CLEAR,
			       mfpr_base + off);
		writel_relaxed(saved_mfpr[gpio], mfpr_base + off);
	}
	mfpr_edge_armed = false;
}

static bool pxa988_can_enter_d1p(void)
{
	if (!apmu_base)
		return false;

	if (readl_relaxed(apmu_base + APMU_DISP_CLK_RES_CTRL) & APMU_DISP_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_DSI1_CLK_RES_CTRL) & APMU_DSI1_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_USB_CLK_RES_CTRL) & APMU_USB_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_SDH0_CLK_RES_CTRL) & APMU_SDH_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_SDH1_CLK_RES_CTRL) & APMU_SDH_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_SDH2_CLK_RES_CTRL) & APMU_SDH_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_GC_CLK_RES_CTRL) & APMU_GC_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_GC2D_CLK_RES_CTRL) & APMU_GC_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_VPU_CLK_RES_CTRL) & APMU_VPU_EN_MASK)
		return false;
	if (readl_relaxed(apmu_base + APMU_CCIC0_CLK_RES_CTRL) & APMU_CCIC0_EN_MASK)
		return false;

	return true;
}

static bool pxa988_can_enter_d1(void)
{
	if (!pxa988_can_enter_d1p())
		return false;

	/*
	 * D1 stops the APB clocks. The TWSI2 clock is always on, so look for a
	 * transfer instead: cutting one short wedges the PMIC bus.
	 */
	if (twsi2_base && readl_relaxed(twsi2_base + TWSI_ISR) & TWSI_ISR_UB)
		return false;

	if (!apbc_base)
		return true;

	if (readl_relaxed(apbc_base + APBC_TWSI0_CLK_RST) & APBC_FNCLK_EN)
		return false;
	if (readl_relaxed(apbc_base + APBC_TWSI1_CLK_RST) & APBC_FNCLK_EN)
		return false;
	if (readl_relaxed(apbc_base + APBC_UART0_CLK_RST) & APBC_FNCLK_EN)
		return false;
	if (readl_relaxed(apbc_base + APBC_UART1_CLK_RST) & APBC_FNCLK_EN)
		return false;

	return true;
}

static void pxa988_core_gic_mask(unsigned int cpu, bool mask)
{
	u32 val = readl_relaxed(core_idle_reg[cpu]);

	if (mask)
		val |= PMUA_GIC_IRQ_GLOBAL_MASK | PMUA_GIC_FIQ_GLOBAL_MASK;
	else
		val &= ~(PMUA_GIC_IRQ_GLOBAL_MASK | PMUA_GIC_FIQ_GLOBAL_MASK);
	writel_relaxed(val, core_idle_reg[cpu]);
}

static void pxa988_core_icu_mask(unsigned int cpu, bool mask)
{
	void __iomem *icu = pxa988_wakeupgen_get_base();
	u32 val;

	if (!icu)
		return;

	val = readl_relaxed(icu + icu_gbl_mask_off[cpu]);
	if (mask)
		val |= ICU_GBL_MASK_IRQ_FIQ;
	else
		val &= ~ICU_GBL_MASK_IRQ_FIQ;
	writel_relaxed(val, icu + icu_gbl_mask_off[cpu]);
}

static void pxa988_update_apcr(u32 clear, u32 set)
{
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&pxa988_mpmu_lock, flags);
	val = readl_relaxed(mpmu_base + MPMU_APCR);
	writel_relaxed((val & ~clear) | set, mpmu_base + MPMU_APCR);
	raw_spin_unlock_irqrestore(&pxa988_mpmu_lock, flags);
}

static void pxa988_set_lpm_regs(unsigned int cpu, enum pxa988_lpm_state state)
{
	u32 core_cfg, mp_cfg, apcr;
	int i;

	core_cfg = readl_relaxed(core_idle_reg[cpu]);
	mp_cfg = readl_relaxed(mp_cfg_reg[cpu]);
	apcr = 0;

	switch (state) {
	case LPM_D2_UDR:
		for (i = 0; i < 2; i++) {
			u32 v = readl_relaxed(mp_cfg_reg[i]);

			v |= PMUA_MP_L2_SRAM_POWER_DOWN;
			writel_relaxed(v, mp_cfg_reg[i]);
		}
		mp_cfg = readl_relaxed(mp_cfg_reg[cpu]);
		apcr |= PXA988_PMUM_VCTCXOSD | PXA988_PMUM_STBYEN;
		fallthrough;
	case LPM_D1:
		apcr |= PXA988_PMUM_APBSD | PXA988_PMUM_SLPEN |
			PXA988_PMUM_DDRCORSD;
		fallthrough;
	case LPM_D1P:
		apcr |= PXA988_PMUM_AXISD;
		fallthrough;
	case LPM_C2:
		/* The cluster goes down once both cores have voted for it. */
		mp_cfg |= PMUA_MP_IDLE | PMUA_MP_POWER_DOWN |
			  PMUA_MP_SCU_SRAM_POWER_DOWN | PMUA_MP_MASK_CLK_OFF;
		core_cfg |= PMUA_CORE_IDLE | PMUA_CORE_POWER_DOWN |
			    PMUA_CORE_L1_SRAM_POWER_DOWN;
		break;
	default:
		return;
	}

	writel_relaxed(core_cfg, core_idle_reg[cpu]);
	if (apcr)
		pxa988_update_apcr(0, apcr);
	writel_relaxed(mp_cfg, mp_cfg_reg[cpu]);

	/* This changes APCR too. */
	if (state >= LPM_D1P)
		pxa988_wakeupgen_set_edge_wake(true);

	pxa988_core_gic_mask(cpu, true);
	pxa988_core_icu_mask(cpu, true);
}

static void pxa988_clr_lpm_regs(unsigned int cpu, bool clr_cluster)
{
	u32 core_cfg, mp_cfg;
	int i;

	pxa988_core_gic_mask(cpu, false);
	pxa988_core_icu_mask(cpu, true);

	core_cfg = readl_relaxed(core_idle_reg[cpu]);
	core_cfg &= ~(PMUA_CORE_IDLE | PMUA_CORE_POWER_DOWN |
		      PMUA_CORE_L1_SRAM_POWER_DOWN);
	writel_relaxed(core_cfg, core_idle_reg[cpu]);

	if (clr_cluster) {
		for (i = 0; i < 2; i++) {
			mp_cfg = readl_relaxed(mp_cfg_reg[i]);
			mp_cfg &= ~(PMUA_MP_IDLE | PMUA_MP_POWER_DOWN |
				    PMUA_MP_L2_SRAM_POWER_DOWN |
				    PMUA_MP_SCU_SRAM_POWER_DOWN |
				    PMUA_MP_MASK_CLK_OFF);
			writel_relaxed(mp_cfg, mp_cfg_reg[i]);
		}
	} else {
		mp_cfg = readl_relaxed(mp_cfg_reg[cpu]);
		mp_cfg &= ~(PMUA_MP_IDLE | PMUA_MP_POWER_DOWN |
			    PMUA_MP_L2_SRAM_POWER_DOWN |
			    PMUA_MP_SCU_SRAM_POWER_DOWN |
			    PMUA_MP_MASK_CLK_OFF);
		writel_relaxed(mp_cfg, mp_cfg_reg[cpu]);
	}

	pxa988_update_apcr(PXA988_PMUM_DDRCORSD | PXA988_PMUM_APBSD |
			   PXA988_PMUM_AXISD | PXA988_PMUM_VCTCXOSD |
			   PXA988_PMUM_STBYEN | PXA988_PMUM_SLPEN, 0);
}

static void pxa988_save_wakeup_sources(void)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pxa988_mpmu_lock, flags);
	saved_awucrm = readl_relaxed(mpmu_base + MPMU_AWUCRM);
	saved_apcr = readl_relaxed(mpmu_base + MPMU_APCR);
	writel_relaxed(saved_awucrm | PXA988_AP_WAKEUP_SOURCES,
		       mpmu_base + MPMU_AWUCRM);
	writel_relaxed(saved_apcr & ~PXA988_ALL_WAKEUP_PORTS,
		       mpmu_base + MPMU_APCR);
	raw_spin_unlock_irqrestore(&pxa988_mpmu_lock, flags);
}

static void pxa988_restore_wakeup_sources(void)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pxa988_mpmu_lock, flags);
	writel_relaxed(saved_awucrm, mpmu_base + MPMU_AWUCRM);
	writel_relaxed(saved_apcr, mpmu_base + MPMU_APCR);
	raw_spin_unlock_irqrestore(&pxa988_mpmu_lock, flags);
}

static void pxa988_log_wakeup_source(void)
{
	u32 wucrs = readl_relaxed(mpmu_base + MPMU_AWUCRS);
	u32 wucrm = readl_relaxed(mpmu_base + MPMU_AWUCRM);
	u32 real = wucrs & wucrm;

	pr_info("pxa988-pm: resume AWUCRS=0x%08x AWUCRM=0x%08x active=0x%08x\n",
		wucrs, wucrm, real);

	if (real & PXA988_PMUM_WAKEUP2 && edge_wake_base) {
		u32 words = edge_wake_size / 4;
		u32 i;

		for (i = 0; i < words && i < 8; i++) {
			u32 sts = readl_relaxed(edge_wake_base + i * 4);

			if (sts)
				pr_info("pxa988-pm: edge wake bank%u=0x%08x\n",
					i, sts);
		}
	}

	if (wucrs & (PXA988_PMUM_SQU_SDH1 | PXA988_PMUM_SDH_23)) {
		u32 val = readl_relaxed(apmu_base + APMU_WAKE_CLR);

		val |= APMU_WAKE_CLR_SD1 | APMU_WAKE_CLR_SD2 | APMU_WAKE_CLR_SD3;
		writel_relaxed(val, apmu_base + APMU_WAKE_CLR);
	}
}

/* Maintenance broadcast while this core was not coherent did not reach it. */
static __always_inline void pxa988_flush_missed(void)
{
	asm volatile("mcr p15, 0, %0, c7, c5, 0" : : "r" (0));	/* ICIALLU */
	local_flush_bp_all();
	local_flush_tlb_all();
}

static int notrace pxa988_powerdown_finisher(unsigned long arg)
{
	void __iomem *scu = (void __iomem *)arg;
	void __iomem *gicd = gic_dist_base;
	unsigned int v;

	/*
	 * Flush L1 D-cache, clear SCTLR.C, and clear ACTLR.SMP BEFORE taking
	 * this core out of SCU coherency (SCU_PM_POWEROFF), so the sibling
	 * core never misses dirty L1 lines.
	 */
	v7_exit_coherency_flush(louis);

	/*
	 * The macro changes the condition flags without telling the compiler.
	 * Do not let a test made before it be used after it.
	 */
	asm volatile("" : : : "cc");

	scu_power_mode(scu, SCU_PM_POWEROFF);

	/*
	 * PXA988 erratum: core can enter C2 even if a local SGI/PPI is already
	 * pending in GIC_DIST_PENDING_SET; abort WFI if so.
	 */
	if (readl_relaxed(gicd + GIC_DIST_PENDING_SET))
		goto abort;

	cpu_do_idle();

abort:
	/* WFI aborted without power-down: restore SCU, coherency & D-cache. */
	scu_power_mode(scu, SCU_PM_NORMAL);

	asm volatile(
		"mrc	p15, 0, %0, c1, c0, 1\n"
		"orr	%0, %0, #(1 << 6)\n"
		"mcr	p15, 0, %0, c1, c0, 1\n"
		"isb\n"
		"mrc	p15, 0, %0, c1, c0, 0\n"
		"orr	%0, %0, #(1 << 2)\n"
		"mcr	p15, 0, %0, c1, c0, 0\n"
		"isb\n"
		: "=&r" (v) : : "cc");

	pxa988_flush_missed();

	return 1;
}

/*
 * With OP-TEE, cores leave coherency, power down and wake up in the Secure
 * world. The argument tells it whether the L2 loses its contents.
 */
static int notrace pxa988_psci_finisher(unsigned long l2_off)
{
	psci_ops.cpu_suspend(l2_off, __pa_symbol(cpu_resume));
	pxa988_flush_missed();

	return 1;
}

static __always_inline void pxa988_power_down(enum pxa988_lpm_state state)
{
	if (optee)
		cpu_suspend(state == LPM_D2_UDR, pxa988_psci_finisher);
	else
		cpu_suspend((unsigned long)scu_base, pxa988_powerdown_finisher);
}

static void __maybe_unused pxa988_poke_core(unsigned int cpu)
{
	dsb(sy);
	writel_relaxed(APMU_WAKEUP_CORE(cpu), apmu_base +
		       APMU_COREn_WAKEUP_CTL(raw_smp_processor_id()));
}

#ifdef CONFIG_SMP
/*
 * SGIs cannot wake a core that is powered down, as the APMU masks the GIC.
 * Ask the APMU too. It ignores that while the core is still on its way down,
 * so repeat it until the core says it is back.
 */
static void pxa988_ipi_wakeup(const struct cpumask *mask)
{
	unsigned int cpu, us;

	for_each_cpu(cpu, mask)
		pxa988_poke_core(cpu);

	/* Pairs with the barrier in pxa988_enter_lpm() */
	smp_mb();
	for_each_cpu(cpu, mask) {
		if (cpu == raw_smp_processor_id())
			continue;
		for (us = 1; READ_ONCE(cpu_going_down[cpu]) &&
			     us < PXA988_WAKE_US; us++) {
			if (us % PXA988_REPOKE_US == 0)
				pxa988_poke_core(cpu);
			udelay(1);
		}
	}
}

static struct irq_chip pxa988_sgi_chip;
static void (*gic_ipi_send_mask)(struct irq_data *d,
				 const struct cpumask *mask);

static void pxa988_ipi_send_mask(struct irq_data *d, const struct cpumask *mask)
{
	gic_ipi_send_mask(d, mask);
	pxa988_ipi_wakeup(mask);
}

/* Give the SGIs a copy of the GIC's irq_chip that also wakes the target. */
static int __init pxa988_init_sgis(void)
{
	struct device_node *np;
	struct irq_domain *domain;
	unsigned int i, virq;

	np = of_find_compatible_node(NULL, NULL, "arm,cortex-a9-gic");
	domain = irq_find_host(np);
	of_node_put(np);

	for (i = 0; domain && i < 8; i++) {
		virq = irq_find_mapping(domain, i);
		if (!virq)
			break;
		if (!i) {
			pxa988_sgi_chip = *irq_get_chip(virq);
			gic_ipi_send_mask = pxa988_sgi_chip.ipi_send_mask;
			pxa988_sgi_chip.ipi_send_mask = pxa988_ipi_send_mask;
		}
		irq_set_chip(virq, &pxa988_sgi_chip);
	}

	return i == 8 ? 0 : -ENODEV;
}
#else
static inline int pxa988_init_sgis(void)
{
	return 0;
}
#endif

#ifdef CONFIG_CPU_IDLE
static bool pxa988_core_is_off(unsigned int cpu)
{
	return readl_relaxed(apmu_base + APMU_CORE_STATUS) &
	       APMU_CORE_STATUS_IDLE(cpu);
}

/*
 * OP-TEE makes a core's SGIs Non-secure again when that core wakes up. Until
 * then the GIC drops the ones that Linux sends to it, so after the cluster lost
 * power the other core must have been up once before anything relies on them.
 */
static void pxa988_wake_other(unsigned int other)
{
	unsigned int wakes = READ_ONCE(cpu_wakes[other]);
	unsigned int us;

	for (us = 0; READ_ONCE(cpu_going_down[other]) &&
		     READ_ONCE(cpu_wakes[other]) == wakes; us++) {
		if (us % PXA988_REPOKE_US == 0)
			pxa988_poke_core(other);
		if (us == USEC_PER_SEC)
			pr_err("pxa988-pm: CPU%u does not wake up\n", other);
		udelay(1);
	}
}

/*
 * Power down this core. CPU0 must come last: it also picks how deep the whole
 * cluster goes, so CPU1 has to be off or offline by then. Returns the state
 * entered, or LPM_C1 if the core never tried.
 */
static __cpuidle int pxa988_enter_lpm(unsigned int cpu,
				      enum pxa988_lpm_state req, bool is_s2idle)
{
	enum pxa988_lpm_state target = LPM_C2;
	bool cluster_lost;

	/*
	 * From here on the GIC may not be able to wake this core. Senders check
	 * the flag after raising an SGI, see pxa988_ipi_wakeup().
	 */
	WRITE_ONCE(cpu_going_down[cpu], true);
	smp_mb();
	if (readl(gic_dist_base + GIC_DIST_PENDING_SET) || cpu_pm_enter()) {
		WRITE_ONCE(cpu_going_down[cpu], false);
		return LPM_C1;
	}

	if (cpu == 0) {
		if (req >= LPM_D1 && (is_s2idle || pxa988_can_enter_d1()))
			target = LPM_D1;
		else if (req >= LPM_D1P && (is_s2idle || pxa988_can_enter_d1p()))
			target = LPM_D1P;

		pxa988_l2_retained = 1;
		pxa988_clean_var(&pxa988_l2_retained, sizeof(u32));
		if (is_s2idle)
			pxa988_arm_mfpr_edge_wake();
		if (target == LPM_D1)
			pxa988_save_wakeup_sources();
		cpu_cluster_pm_enter();
	}

	pxa988_set_reset_handler(cpu, __pa(pxa988_cpu_resume));
	pxa988_set_lpm_regs(cpu, target);

	ct_cpuidle_enter();
	pxa988_power_down(target);
	ct_cpuidle_exit();

	WRITE_ONCE(cpu_wakes[cpu], cpu_wakes[cpu] + 1);
	WRITE_ONCE(cpu_going_down[cpu], false);
	pxa988_clr_lpm_regs(cpu, false);

	if (cpu == 0) {
		if (target == LPM_D1)
			pxa988_restore_wakeup_sources();
		pxa988_disarm_mfpr_edge_wake();
		if (target >= LPM_D1P)
			pxa988_wakeupgen_set_edge_wake(false);
	}

	/* Only if the cluster really lost power, and only the first core. */
	raw_spin_lock(&pxa988_lpm_lock);
	cluster_lost = !(readl_relaxed(gic_dist_base + GIC_DIST_CTRL) & 1);
	if (cluster_lost)
		cpu_cluster_pm_exit();
	raw_spin_unlock(&pxa988_lpm_lock);

	cpu_pm_exit();

	/* The coupled path brings both cores back by itself. */
	if (optee && is_s2idle && cluster_lost && cpu_online(cpu ^ 1))
		pxa988_wake_other(cpu ^ 1);

	return target;
}

/*
 * Runtime idle: the coupled framework brings both cores here together, so
 * neither powers down while the other still runs and sends it SGIs.
 */
static __cpuidle int pxa988_enter_idle(struct cpuidle_device *dev,
				       struct cpuidle_driver *drv, int index)
{
	unsigned int cpu = dev->cpu, other = cpu ^ 1;
	bool pair = cpu_online(other);
	unsigned int us = 0;
	int entered = LPM_C1;

	if (atomic_read(&pxa988_c2_disabled))
		goto done;

	/* CPU1 may also give up, or take too long. */
	while (cpu == 0 && pair && !pxa988_core_is_off(1)) {
		if (READ_ONCE(cpu_done[1]) || us++ > PXA988_CORE_OFF_US)
			goto done;
		udelay(1);
	}

	/*
	 * The core code must not do this: if it fails there, only one core
	 * falls back to C1 and the other waits here for it.
	 */
	tick_broadcast_enable();
	if (!tick_broadcast_enter()) {
		entered = pxa988_enter_lpm(cpu, index, false);
		tick_broadcast_exit();
	}

done:
	WRITE_ONCE(cpu_done[cpu], true);
	if (pair) {
		/*
		 * Both must be up before either leaves. A wake request sent
		 * before the core is really off is ignored, so repeat it.
		 */
		if (!READ_ONCE(cpu_done[other]))
			smp_send_reschedule(other);
		for (us = 1; !READ_ONCE(cpu_done[other]); us++) {
			if (us % PXA988_REPOKE_US == 0)
				pxa988_poke_core(other);
			if (us == USEC_PER_SEC)
				pr_err("pxa988-pm: CPU%u does not wake up\n",
				       other);
			udelay(1);
		}
		cpuidle_coupled_parallel_barrier(dev, &pxa988_exit_barrier);
	}
	WRITE_ONCE(cpu_done[cpu], false);

	return entered;
}

/*
 * s2idle does not go through the coupled framework. CPU1 powers down on its
 * own; CPU0 goes back to the idle loop until that has happened.
 */
static __cpuidle int pxa988_enter_s2idle(struct cpuidle_device *dev,
					 struct cpuidle_driver *drv, int index)
{
	unsigned int cpu = dev->cpu, us = 0;

	while (cpu == 0 && cpu_online(1) && !pxa988_core_is_off(1)) {
		if (us++ > PXA988_CORE_OFF_US)
			return LPM_C1;
		udelay(1);
	}

	return pxa988_enter_lpm(cpu, index, true);
}

static struct cpuidle_driver pxa988_cpuidle_driver = {
	.name = "pxa988_cpuidle",
	.owner = THIS_MODULE,
	.states = {
		[LPM_C1] = {
			.enter			= arm_cpuidle_simple_enter,
			.exit_latency		= 18,
			.target_residency	= 36,
			.name			= "C1",
			.desc			= "ARM Cortex-A9 WFI",
		},
		/* Latencies of the coupled states are the vendor 3.4 ones */
		[LPM_C2] = {
			.enter			= pxa988_enter_idle,
			.exit_latency		= 450,
			.target_residency	= 900,
			.flags			= CPUIDLE_FLAG_COUPLED |
						  CPUIDLE_FLAG_RCU_IDLE,
			.name			= "C2",
			.desc			= "Cores + SCU power down",
		},
		[LPM_D1P] = {
			.enter			= pxa988_enter_idle,
			.enter_s2idle		= pxa988_enter_s2idle,
			.exit_latency		= 500,
			.target_residency	= 1000,
			.flags			= CPUIDLE_FLAG_COUPLED |
						  CPUIDLE_FLAG_RCU_IDLE,
			.name			= "D1p",
			.desc			= "AP subsystem idle (AXI off)",
		},
		[LPM_D1] = {
			.enter			= pxa988_enter_idle,
			.enter_s2idle		= pxa988_enter_s2idle,
			.exit_latency		= 600,
			.target_residency	= 1200,
			.flags			= CPUIDLE_FLAG_COUPLED |
						  CPUIDLE_FLAG_RCU_IDLE,
			.name			= "D1",
			.desc			= "Chip idle (AXI/DDR/APB off)",
		},
	},
	.state_count = 4,
};

/* Hide the states above @max from the governors, and from s2idle. */
static void pxa988_limit_idle(int max)
{
	int i;

	for (i = LPM_C2; i < pxa988_cpuidle_driver.state_count; i++)
		cpuidle_driver_state_disabled(&pxa988_cpuidle_driver, i,
					      i > max);
}

/* Maximum runtime cpuidle state (0=C1, 1=C2, 2=D1p, 3=D1). */
static int pxa988_max_lpm = LPM_C1;
static bool idle_registered;

static int pxa988_set_max_lpm(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint_minmax(val, kp, LPM_C1, LPM_D1);

	if (!ret && idle_registered)
		pxa988_limit_idle(pxa988_max_lpm);

	return ret;
}

static const struct kernel_param_ops pxa988_max_lpm_ops = {
	.set = pxa988_set_max_lpm,
	.get = param_get_int,
};
module_param_cb(max_lpm, &pxa988_max_lpm_ops, &pxa988_max_lpm, 0644);

/* s2idle always uses the deepest state, whatever max_lpm says. */
static int pxa988_s2idle_prepare_late(void)
{
	pxa988_limit_idle(LPM_D1);
	return 0;
}

static void pxa988_s2idle_restore_early(void)
{
	pxa988_limit_idle(pxa988_max_lpm);
}

static const struct platform_s2idle_ops pxa988_s2idle_ops = {
	.prepare_late	= pxa988_s2idle_prepare_late,
	.restore_early	= pxa988_s2idle_restore_early,
};
#endif /* CONFIG_CPU_IDLE */

#ifdef CONFIG_PM_SLEEP
static int pxa988_pm_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_STANDBY || state == PM_SUSPEND_MEM;
}

static int pxa988_pm_enter(suspend_state_t state)
{
	enum pxa988_lpm_state lpm = (state == PM_SUSPEND_MEM) ?
				    LPM_D2_UDR : LPM_D1;
	unsigned int cpu = smp_processor_id();

	pxa988_set_reset_handler(cpu, __pa(pxa988_cpu_resume));
	pxa988_arm_mfpr_edge_wake();
	pxa988_save_wakeup_sources();

	cpu_pm_enter();
	cpu_cluster_pm_enter();

	if (lpm == LPM_D2_UDR) {
		pxa988_l2_retained = 0;
		pxa988_clean_var(&pxa988_l2_retained, sizeof(u32));
#ifdef CONFIG_CACHE_L2X0
		if (!optee)
			outer_disable();
#endif
	} else {
		pxa988_l2_retained = 1;
		pxa988_clean_var(&pxa988_l2_retained, sizeof(u32));
	}

	pxa988_set_lpm_regs(cpu, lpm);

	pxa988_power_down(lpm);

	pxa988_clr_lpm_regs(cpu, true);
	pxa988_log_wakeup_source();
	pxa988_disarm_mfpr_edge_wake();
	pxa988_restore_wakeup_sources();
	pxa988_wakeupgen_set_edge_wake(false);

#ifdef CONFIG_CACHE_L2X0
	if (lpm == LPM_D2_UDR && !optee)
		outer_resume();
#endif

	cpu_cluster_pm_exit();
	cpu_pm_exit();

	return 0;
}

static const struct platform_suspend_ops pxa988_pm_ops = {
	.valid	= pxa988_pm_valid,
	.enter	= pxa988_pm_enter,
};
#endif /* CONFIG_PM_SLEEP */

static int __init pxa988_pm_init(void)
{
	struct device_node *np;
	struct resource res;
	u32 val;

	if (!of_machine_is_compatible("marvell,pxa988") &&
	    !of_machine_is_compatible("marvell,pxa986"))
		return 0;

	optee = pxa988_has_optee();

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-apmu");
	if (np) {
		apmu_base = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-apbc");
	if (np) {
		apbc_base = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-mpmu");
	if (np) {
		mpmu_base = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_node_by_path("i2c2");
	if (np) {
		twsi2_base = of_iomap(np, 0);
		of_node_put(np);
	}

	/* With OP-TEE the SCU and the warm reset vector are Secure-only. */
	np = of_find_compatible_node(NULL, NULL, "arm,cortex-a9-scu");
	if (np && !optee) {
		scu_base = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "arm,cortex-a9-gic");
	if (np) {
		gic_dist_base = of_iomap(np, 0);
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-edge-wakeup");
	if (np) {
		if (!of_address_to_resource(np, 0, &res)) {
			edge_wake_base = of_iomap(np, 0);
			edge_wake_size = resource_size(&res);
		}
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL, "pinconf-single");
	if (np) {
		mfpr_base = of_iomap(np, 0);
		of_node_put(np);
	}

	if (optee && !psci_ops.cpu_suspend) {
		pr_err("pxa988-pm: OP-TEE without PSCI cpu_suspend\n");
		return -ENODEV;
	}

	if (!apmu_base || !mpmu_base || !gic_dist_base ||
	    (!scu_base && !optee)) {
		pr_err("pxa988-pm: missing APMU, MPMU, SCU or GIC base\n");
		return -ENODEV;
	}

	if (pxa988_init_resume_lock()) {
		pr_err("pxa988-pm: missing memory for the resume lock\n");
		return -ENODEV;
	}

	core_idle_reg[0] = apmu_base + APMU_CORE0_IDLE;
	core_idle_reg[1] = apmu_base + APMU_CORE1_IDLE;
	mp_cfg_reg[0] = apmu_base + APMU_MP_CFG0;
	mp_cfg_reg[1] = apmu_base + APMU_MP_CFG1;

	pxa988_wakeupgen_set_mpmu(mpmu_base);

#ifdef CONFIG_CACHE_L2X0
	/* Read by pxa988_cpu_resume() with the L2 off. */
	pxa988_clean_var(&l2x0_saved_regs, sizeof(l2x0_saved_regs));
	pxa988_l2x0_regs_phys = __pa(&l2x0_saved_regs);
	pxa988_clean_var(&pxa988_l2x0_regs_phys, sizeof(u32));
#endif

	/* Configure APCR defaults: DTCMSD, BBSD, MSASLPEN, DSPSD; clear STBYEN */
	val = readl_relaxed(mpmu_base + MPMU_APCR);
	val |= PXA988_PMUM_DTCMSD | PXA988_PMUM_BBSD |
	       PXA988_PMUM_MSASLPEN | PXA988_PMUM_DSPSD;
	val &= ~PXA988_PMUM_STBYEN;
	writel_relaxed(val, mpmu_base + MPMU_APCR);

	/* Keep async abort-safe wakeup bits enabled */
	val = readl_relaxed(mpmu_base + MPMU_AWUCRM);
	val |= PXA988_PMUM_AP_ASYNC_INT | PXA988_PMUM_AP_FULL_IDLE;
	writel_relaxed(val, mpmu_base + MPMU_AWUCRM);

	/* Enable SCU standby bit */
	if (scu_base) {
		val = readl_relaxed(scu_base + SCU_CTRL_OFFSET);
		val |= SCU_CTRL_STANDBY_EN;
		writel_relaxed(val, scu_base + SCU_CTRL_OFFSET);
	}

	/* Set power stable timer to 10 us */
	writel_relaxed(0x28207, apmu_base + APMU_PWR_STBL_TIMER);

	/* Ensure CIU warm reset vector points at our per-CPU dispatcher */
	np = of_find_compatible_node(NULL, NULL, "marvell,pxa988-ciu");
	if (np && !optee) {
		void __iomem *ciu = of_iomap(np, 0);

		if (ciu) {
			writel_relaxed(pxa988_get_reset_entry_phys(),
				       ciu + 0x0d8);
			dsb(sy);
			iounmap(ciu);
		}
		of_node_put(np);
	}

	if (pxa988_init_sgis()) {
		pr_err("pxa988-pm: cannot take over the SGIs\n");
		return -ENODEV;
	}

#ifdef CONFIG_PM_SLEEP
	suspend_set_ops(&pxa988_pm_ops);
#endif

#ifdef CONFIG_CPU_IDLE
	if (cpuidle_register(&pxa988_cpuidle_driver, cpu_possible_mask)) {
		pr_warn("pxa988-pm: failed to register cpuidle driver\n");
	} else {
		idle_registered = true;
		pxa988_limit_idle(pxa988_max_lpm);
		s2idle_set_ops(&pxa988_s2idle_ops);
	}
#endif

	pr_info("pxa988-pm: initialized C1/C2/D1p/D1 idle + s2idle/standby/mem\n");
	return 0;
}
late_initcall(pxa988_pm_init);
