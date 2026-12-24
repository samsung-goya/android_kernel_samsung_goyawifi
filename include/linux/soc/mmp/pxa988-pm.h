/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MMP_PXA988_PM_H
#define __LINUX_SOC_MMP_PXA988_PM_H

#include <linux/spinlock_types.h>
#include <linux/types.h>

/* MPMU APCR (0x1000) bits */
#define PXA988_PMUM_AXISD		BIT(31)
#define PXA988_PMUM_DSPSD		BIT(30)
#define PXA988_PMUM_SLPEN		BIT(29)
#define PXA988_PMUM_DTCMSD		BIT(28)
#define PXA988_PMUM_DDRCORSD		BIT(27)
#define PXA988_PMUM_APBSD		BIT(26)
#define PXA988_PMUM_BBSD		BIT(25)
#define PXA988_PMUM_INTCLR		BIT(24)
#define PXA988_PMUM_SLPWP0		BIT(23)
#define PXA988_PMUM_SLPWP1		BIT(22)
#define PXA988_PMUM_SLPWP2		BIT(21)
#define PXA988_PMUM_SLPWP3		BIT(20)
#define PXA988_PMUM_VCTCXOSD		BIT(19)
#define PXA988_PMUM_SLPWP4		BIT(18)
#define PXA988_PMUM_SLPWP5		BIT(17)
#define PXA988_PMUM_SLPWP6		BIT(16)
#define PXA988_PMUM_SLPWP7		BIT(15)
#define PXA988_PMUM_MSASLPEN		BIT(14)
#define PXA988_PMUM_STBYEN		BIT(13)

/* MPMU AWUCRM / AWUCRS (0x104c / 0x1048) bits */
#define PXA988_PMUM_AP_ASYNC_INT	BIT(25)
#define PXA988_PMUM_AP_FULL_IDLE	BIT(24)
#define PXA988_PMUM_SQU_SDH1		BIT(23)
#define PXA988_PMUM_SDH_23		BIT(22)
#define PXA988_PMUM_KEYPRESS		BIT(21)
#define PXA988_PMUM_TRACKBALL		BIT(20)
#define PXA988_PMUM_NEWROTARY		BIT(19)
#define PXA988_PMUM_WDT			BIT(18)
#define PXA988_PMUM_RTC_ALARM		BIT(17)
#define PXA988_PMUM_AP2_TIMER_3		BIT(13)
#define PXA988_PMUM_AP2_TIMER_2		BIT(12)
#define PXA988_PMUM_AP2_TIMER_1		BIT(11)
#define PXA988_PMUM_AP1_TIMER_3		BIT(10)
#define PXA988_PMUM_AP1_TIMER_2		BIT(9)
#define PXA988_PMUM_AP1_TIMER_1		BIT(8)
#define PXA988_PMUM_WAKEUP7		BIT(7)
#define PXA988_PMUM_WAKEUP6		BIT(6)
#define PXA988_PMUM_WAKEUP5		BIT(5)
#define PXA988_PMUM_WAKEUP4		BIT(4)
#define PXA988_PMUM_WAKEUP3		BIT(3)
#define PXA988_PMUM_WAKEUP2		BIT(2)
#define PXA988_PMUM_WAKEUP1		BIT(1)
#define PXA988_PMUM_WAKEUP0		BIT(0)

#if IS_ENABLED(CONFIG_MACH_PXA988_DT)
/* Protects MPMU APCR and AWUCRM */
extern raw_spinlock_t pxa988_mpmu_lock;
/* Protects APMU CC2_AP: core resets and the CPU peripheral clock divider */
extern raw_spinlock_t pxa988_cc2_lock;

void pxa988_wakeupgen_set_edge_wake(bool enable);
void __iomem *pxa988_wakeupgen_get_base(void);
void pxa988_wakeupgen_set_mpmu(void __iomem *mpmu_base);
#else
static inline void pxa988_wakeupgen_set_edge_wake(bool enable) {}
static inline void __iomem *pxa988_wakeupgen_get_base(void) { return NULL; }
static inline void pxa988_wakeupgen_set_mpmu(void __iomem *mpmu_base) {}
#endif

#if IS_ENABLED(CONFIG_MACH_PXA988_DT) && \
    (IS_ENABLED(CONFIG_PM_SLEEP) || IS_ENABLED(CONFIG_CPU_IDLE))
void pxa988_c2_disable(void);
void pxa988_c2_enable(void);
void pxa988_set_reset_handler(unsigned int cpu, u32 phys_addr);
u32 pxa988_get_reset_entry_phys(void);
void pxa988_edge_wake_set_gpio(unsigned int gpio, bool on);
#else
static inline void pxa988_c2_disable(void) {}
static inline void pxa988_c2_enable(void) {}
static inline void pxa988_set_reset_handler(unsigned int cpu, u32 phys_addr) {}
static inline u32 pxa988_get_reset_entry_phys(void) { return 0; }
static inline void pxa988_edge_wake_set_gpio(unsigned int gpio, bool on) {}
#endif

#endif /* __LINUX_SOC_MMP_PXA988_PM_H */
