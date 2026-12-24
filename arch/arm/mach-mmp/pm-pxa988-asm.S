/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Marvell PXA988/PXA986 Cortex-A9 warm-reset dispatcher & pre-MMU resume entry
 *
 * Minimal pre-MMU assembly required on Cortex-A9 before branching into
 * mainline cpu_resume: invalidates L1, restores SCU normal mode / enable,
 * and restores PL310 control registers without invalidating ways when L2
 * SRAM was retained (D1p / D1).
 */

#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/hardware/cache-l2x0.h>

#define SCU_PHYS_BASE		0xd1dfe000
#define SCU_CTRL		(SCU_PHYS_BASE + 0x00)
#define SCU_CPU_STATUS		(SCU_PHYS_BASE + 0x08)
#define SCU_INVALIDATE		(SCU_PHYS_BASE + 0x0c)
#define SCU_DIAG_CTRL		(SCU_PHYS_BASE + 0x30)

	.data
	.align 2

ENTRY(pxa988_cpu_reset_entry)
	mrc	p15, 0, r0, c0, c0, 5
	and	r0, r0, #0xf
	adr	r1, pxa988_reset_handlers
	ldr	r2, [r1, r0, lsl #2]
	bx	r2
ENDPROC(pxa988_cpu_reset_entry)

ENTRY(pxa988_cpu_resume)
	/* Invalidate L1 I-cache & BTB before enabling I-cache/branch pred */
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0		@ ICIALLU
	mcr	p15, 0, r0, c7, c5, 6		@ BPIALL
	dsb	sy
	isb

	mrc	p15, 0, r0, c1, c0, 0
	orr	r0, r0, #0x1800
	mcr	p15, 0, r0, c1, c0, 0
	isb

	bl	v7_invalidate_l1

	mrc	p15, 0, r0, c0, c0, 5
	and	r0, r0, #0xf

	/*
	 * Both cores can wake at once after a cluster power-down. The lock is
	 * in memory that is never cached, as the MMU and caches are still off.
	 */
	adr	r1, pxa988_resume_lock_phys
	ldr	r1, [r1]
	mov	r3, #1
1:	ldrex	r4, [r1]
	teq	r4, #0
	wfene
	strexeq	r4, r3, [r1]
	teqeq	r4, #0
	bne	1b
	dmb	sy

	ldr	r2, =SCU_CTRL
	ldr	r3, [r2]
	tst	r3, #1
	bne	scu_on

#ifdef CONFIG_ARM_ERRATA_764369
	ldr	r5, =SCU_DIAG_CTRL
	ldr	r4, [r5]
	orr	r4, r4, #1
	str	r4, [r5]
#endif
	orr	r3, r3, #0x21
	str	r3, [r2]
	mov	r4, #0xff
	ldr	r5, =SCU_INVALIDATE
	str	r4, [r5]
	dsb	sy

scu_on:
	/* Join coherency only once the SCU is ready for it. */
	ldr	r2, =SCU_CPU_STATUS
	ldrb	r3, [r2, r0]
	bic	r3, r3, #0x3
	strb	r3, [r2, r0]
	dsb	sy

#ifdef CONFIG_CACHE_L2X0
	adr	r4, pxa988_l2_retained
	ldr	r5, [r4]
	cmp	r5, #0
	beq	done_l2

	adr	r2, pxa988_l2x0_regs_phys
	ldr	r2, [r2]
	cmp	r2, #0
	beq	done_l2

	ldr	r3, [r2]
	cmp	r3, #0
	beq	done_l2

	ldr	r4, [r3, #L2X0_CTRL]
	tst	r4, #L2X0_CTRL_EN
	bne	done_l2

	ldmia	r2, {r4-r7}
	str	r5, [r3, #L2X0_AUX_CTRL]
	str	r6, [r3, #L310_TAG_LATENCY_CTRL]
	str	r7, [r3, #L310_DATA_LATENCY_CTRL]
	add	r2, r2, #16
	ldmia	r2, {r4-r7}
	str	r4, [r3, #L310_ADDR_FILTER_START]
	str	r5, [r3, #L310_ADDR_FILTER_END]
	str	r6, [r3, #L310_PREFETCH_CTRL]
	str	r7, [r3, #L310_POWER_CTRL]
	dsb	sy
	mov	r4, #L2X0_CTRL_EN
	str	r4, [r3, #L2X0_CTRL]
	dsb	sy
done_l2:
#endif
	adr	r1, pxa988_resume_lock_phys
	ldr	r1, [r1]
	mov	r3, #0
	dmb	sy
	str	r3, [r1]
	dsb	sy
	sev
	clrex
	b	cpu_resume
ENDPROC(pxa988_cpu_resume)

	.align 2
	.globl pxa988_reset_handlers
pxa988_reset_handlers:
	.long	0
	.long	0

	.globl pxa988_resume_lock_phys
pxa988_resume_lock_phys:
	.long	0

	.globl pxa988_l2_retained
pxa988_l2_retained:
	.long	0

	.globl pxa988_l2x0_regs_phys
pxa988_l2x0_regs_phys:
	.long	0
