/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Marvell PXA988/PXA986 DROTS deadzone thermal estimator (header)
 */

#ifndef _PXA988_THERMAL_EST_H_
#define _PXA988_THERMAL_EST_H_

#include <linux/types.h>

/* DROTS dual-range calibration constants (millidegrees Celsius) */
#define PXA988_HIGH_BASE_MC		80000
#define PXA988_HIGH_STEP_MC		2500
#define PXA988_HIGH_MAX_BIN		15

#define PXA988_LOW_BASE_MC		20000
#define PXA988_LOW_STEP_MC		2500
#define PXA988_LOW_SAT_BIN		14
#define PXA988_LOW_CEIL_MC		(PXA988_LOW_BASE_MC + \
					 PXA988_LOW_SAT_BIN * PXA988_LOW_STEP_MC)

/**
 * struct pxa988_thermal_est - 3-state fixed-point RC Tobit observer
 *
 * Estimates die junction temperature across the (55 C, 80 C) dual-censored
 * DROTS deadzone using:
 *   - t_j_q8:     die junction temperature (mC << 8)
 *   - t_p_q8:     filtered SoC-coupled PCB temperature (mC << 8)
 *   - b_board_q8: slow bias between board thermistor and SoC-coupled PCB
 *                 (absorbs nearby charger / enclosure self-heating)
 */
struct pxa988_thermal_est {
	bool initialized;
	u64 last_jiffies;
	s32 t_j_q8;
	s32 t_p_q8;
	s32 b_board_q8;
};

void pxa988_thermal_est_init(struct pxa988_thermal_est *est);

/**
 * pxa988_thermal_est_update - Update estimator and return die temp in mC
 * @est:          estimator state
 * @high_bin:     decoded DROTS high-range binary code (0..15)
 * @low_bin:      decoded DROTS low-range binary code (0..15), or <0 if unused
 * @has_board:    true if @board_mc is a valid reading
 * @board_mc:     board thermistor temperature (mC)
 * @has_amb:      true if @amb_mc is a valid reading
 * @amb_mc:       ambient/chamber temperature (mC)
 * @cpu_util_pm:  aggregate CPU busy utilization (0..1000 permille)
 * @freq_ratio_pm: CPU frequency ratio relative to max OPP (0..1000 permille)
 *
 * Safety invariant: when @high_bin >= 1, the exact hardware high-range
 * temperature is returned immediately without estimator lag or clamping.
 */
int pxa988_thermal_est_update(struct pxa988_thermal_est *est,
			      int high_bin, int low_bin,
			      bool has_board, int board_mc,
			      bool has_amb, int amb_mc,
			      unsigned int cpu_util_pm,
			      unsigned int freq_ratio_pm);

#endif /* _PXA988_THERMAL_EST_H_ */
