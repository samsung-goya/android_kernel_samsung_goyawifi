// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 DROTS deadzone thermal estimator
 *
 * Implements a lightweight 3-state fixed-point (mC << 8) RC Tobit observer
 * ([T_j, T_p, b_board]) to interpolate the (55 C, 80 C) dual-censored gap
 * between DROTS low-range (20.0 + 2.5 * lbin C, right-censored at lbin=14)
 * and DROTS high-range (80.0 + 2.5 * hbin C, left-censored at hbin=0).
 *
 * Safety invariant: whenever high_bin >= 1 (> 80 C), the exact raw hardware
 * reading is returned immediately so thermal trips stay hardware-authoritative.
 */

#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/minmax.h>

#include "pxa988_thermal_est.h"

#define EST_Q_SHIFT		8
#define EST_Q(mc)		((s32)((mc) * (1 << EST_Q_SHIFT)))
#define EST_TO_MC(q8)		((int)((q8) >> EST_Q_SHIFT))

/*
 * Empirical RC thermal parameters measured on PXA986:
 *   - tau_jp_ms: fast die-to-PCB time constant (~2 s)
 *   - tau_p_ms:  board thermistor smoothing / PCB coupling constant (~6 s)
 *   - bias_tau_ms: slow bias adaptation constant (~60 s)
 */
#define EST_TAU_JP_MS		2000
#define EST_TAU_P_MS		6000
#define EST_TAU_BIAS_MS		60000

#define EST_DT_MIN_MS		100
#define EST_DT_MAX_MS		10000

/*
 * Die-above-PCB offset model (mC):
 *   delta_jp = IDLE_DELTA_MC + DYN_DELTA_MC * (util_pm * freq_pm / 1e6)
 */
#define EST_IDLE_DELTA_MC	7000
#define EST_DYN_DELTA_MC	26000

/* Clamp bounds for slow PCB thermistor bias state (mC) */
#define EST_BIAS_MIN_MC		(-12000)
#define EST_BIAS_MAX_MC		12000

/*
 * Fixed-point first-order exponential relaxation:
 *   val += (target - val) * min(dt_ms, tau_ms) / tau_ms
 */
static s32 est_relax_q8(s32 val, s32 target, u32 dt_ms, u32 tau_ms)
{
	s64 delta = (s64)target - (s64)val;
	u32 step = min(dt_ms, tau_ms);

	return val + (s32)div_s64(delta * (s64)step, (s64)tau_ms);
}

static s32 est_power_offset_mc(unsigned int cpu_util_pm,
			       unsigned int freq_ratio_pm)
{
	u32 util = min(cpu_util_pm, 1000U);
	u32 freq = min(freq_ratio_pm, 1000U);
	u32 p_pm = (util * freq) / 1000U;

	return EST_IDLE_DELTA_MC + (s32)((EST_DYN_DELTA_MC * (s64)p_pm) / 1000);
}

void pxa988_thermal_est_init(struct pxa988_thermal_est *est)
{
	est->initialized = false;
	est->last_jiffies = jiffies;
	est->t_j_q8 = EST_Q(PXA988_LOW_CEIL_MC);
	est->t_p_q8 = EST_Q(35000);
	est->b_board_q8 = 0;
}

int pxa988_thermal_est_update(struct pxa988_thermal_est *est,
			      int high_bin, int low_bin,
			      bool has_board, int board_mc,
			      bool has_amb, int amb_mc,
			      unsigned int cpu_util_pm,
			      unsigned int freq_ratio_pm)
{
	u64 now = get_jiffies_64();
	u32 dt_ms;
	s32 p_offset_mc, p_offset_q8, board_q8, target_j_q8;
	bool low_valid = (low_bin >= 0 && low_bin < PXA988_LOW_SAT_BIN);
	int high_mc = PXA988_HIGH_BASE_MC + high_bin * PXA988_HIGH_STEP_MC;
	int low_mc = PXA988_LOW_BASE_MC + low_bin * PXA988_LOW_STEP_MC;
	int out_mc;

	if (!est->initialized) {
		est->initialized = true;
		est->last_jiffies = now;
		p_offset_mc = est_power_offset_mc(cpu_util_pm, freq_ratio_pm);

		if (high_bin >= 1) {
			est->t_j_q8 = EST_Q(high_mc);
			est->t_p_q8 = has_board ? EST_Q(board_mc) :
						  EST_Q(high_mc - p_offset_mc);
			return high_mc;
		}
		if (low_valid) {
			est->t_j_q8 = EST_Q(low_mc);
			est->t_p_q8 = has_board ? EST_Q(board_mc) :
						  EST_Q(low_mc - p_offset_mc);
			return low_mc;
		}
		if (has_board) {
			est->t_p_q8 = EST_Q(board_mc);
			out_mc = clamp(board_mc + p_offset_mc,
				       PXA988_LOW_CEIL_MC, PXA988_HIGH_BASE_MC);
		} else if (has_amb) {
			est->t_p_q8 = EST_Q(amb_mc + 5000);
			out_mc = clamp(amb_mc + 5000 + p_offset_mc,
				       PXA988_LOW_CEIL_MC, PXA988_HIGH_BASE_MC);
		} else {
			est->t_p_q8 = EST_Q(PXA988_LOW_CEIL_MC - p_offset_mc);
			out_mc = PXA988_HIGH_BASE_MC;
		}
		est->t_j_q8 = EST_Q(out_mc);
		return out_mc;
	}

	dt_ms = jiffies_to_msecs((unsigned long)(now - est->last_jiffies));
	dt_ms = clamp(dt_ms, EST_DT_MIN_MS, EST_DT_MAX_MS);
	est->last_jiffies = now;

	p_offset_mc = est_power_offset_mc(cpu_util_pm, freq_ratio_pm);
	p_offset_q8 = EST_Q(p_offset_mc);

	/*
	 * Update filtered PCB state (t_p) from board thermistor minus learned
	 * slow bias (b_board). If board thermistor is absent, gently relax t_p
	 * toward ambient (if available) or hold last value.
	 */
	if (has_board) {
		board_q8 = EST_Q(board_mc);
		est->t_p_q8 = est_relax_q8(est->t_p_q8,
					   board_q8 - est->b_board_q8,
					   dt_ms, EST_TAU_P_MS);
	} else if (has_amb) {
		est->t_p_q8 = est_relax_q8(est->t_p_q8,
					   EST_Q(amb_mc + 5000),
					   dt_ms, EST_TAU_P_MS * 2);
	}

	/*
	 * Regime 1: High-range uncensored (> 80 C).
	 * Return raw hardware reading immediately; never lag or clamp.
	 */
	if (high_bin >= 1) {
		est->t_j_q8 = EST_Q(high_mc);
		if (has_board) {
			s32 obs_bias_q8 = EST_Q(board_mc) -
					  (est->t_j_q8 - p_offset_q8);
			est->b_board_q8 = est_relax_q8(est->b_board_q8,
						       obs_bias_q8,
						       dt_ms, EST_TAU_BIAS_MS);
			est->b_board_q8 = clamp(est->b_board_q8,
						EST_Q(EST_BIAS_MIN_MC),
						EST_Q(EST_BIAS_MAX_MC));
		}
		return high_mc;
	}

	/*
	 * Regime 2: Low-range uncensored (< 55 C).
	 * Return exact low-range reading and slowly adapt PCB bias state so
	 * charger/enclosure self-heating near the board thermistor is cancelled.
	 */
	if (low_valid) {
		est->t_j_q8 = EST_Q(low_mc);
		if (has_board) {
			s32 obs_bias_q8 = EST_Q(board_mc) -
					  (est->t_j_q8 - p_offset_q8);
			est->b_board_q8 = est_relax_q8(est->b_board_q8,
						       obs_bias_q8,
						       dt_ms, EST_TAU_BIAS_MS);
			est->b_board_q8 = clamp(est->b_board_q8,
						EST_Q(EST_BIAS_MIN_MC),
						EST_Q(EST_BIAS_MAX_MC));
		}
		return low_mc;
	}

	/*
	 * Regime 3: Deadzone [55 C, 80 C].
	 * Predict junction temperature from filtered PCB node + dynamic power
	 * offset, clamped strictly inside the dual-censored interval.
	 */
	if (!has_board && !has_amb)
		return PXA988_HIGH_BASE_MC;

	target_j_q8 = est->t_p_q8 + p_offset_q8;
	est->t_j_q8 = est_relax_q8(est->t_j_q8, target_j_q8,
				   dt_ms, EST_TAU_JP_MS);
	est->t_j_q8 = clamp(est->t_j_q8,
			    EST_Q(PXA988_LOW_CEIL_MC),
			    EST_Q(PXA988_HIGH_BASE_MC));

	out_mc = EST_TO_MC(est->t_j_q8);
	return clamp(out_mc, PXA988_LOW_CEIL_MC, PXA988_HIGH_BASE_MC);
}
