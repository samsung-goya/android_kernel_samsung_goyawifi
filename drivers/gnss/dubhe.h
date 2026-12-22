/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Marvell Dubhe GNSS receiver: navigation data and position solution
 */

#ifndef _GNSS_DUBHE_H
#define _GNSS_DUBHE_H

#include <linux/types.h>

#define DUBHE_NUM_SV		32
#define DUBHE_MAX_OBS		12
#define DUBHE_MS_PER_WEEK	604800000

#define DUBHE_SUBFRAME_BITS	300
/* Checking a subframe needs the last two bits of the one before it */
#define DUBHE_HISTORY_BITS	(DUBHE_SUBFRAME_BITS + 2)

#define DUBHE_NMEA_LEN		1024

/* Broadcast orbit and clock, as transmitted (see IS-GPS-200) */
struct dubhe_eph {
	bool valid;
	u8 iode;
	u8 health;
	u16 week;
	s32 tgd, toc, af2, af1, af0;
	s32 crs, dn, m0, cuc, cus, toe;
	u32 ecc, sqrta;
	s32 cic, om0, cis, i0, crc, w, omd, idot;
};

struct dubhe_iono {
	bool valid;
	s8 alpha[4];
	s8 beta[4];
};

struct dubhe_obs {
	const struct dubhe_eph *eph;
	u8 sv;
	u8 cn0;			/* dB-Hz */
	s32 tx_ms;		/* transmit time in the week, whole part */
	s32 chips;		/* and the rest, in chips and 2^-30 chips */
	s32 frac;
	s32 doppler;		/* 2^-21 cycles per ms */
	u32 msec;		/* receiver clock */
	/* Results */
	bool used;
	s16 elevation;		/* degrees */
	s16 azimuth;
};

/* Range smoothing with the Doppler, kept for each satellite */
struct dubhe_smooth {
	u32 msec;
	u32 count;
	double range;
	double rate;
};

struct dubhe_fix {
	bool valid;
	u8 num_used;
	s32 tow_ms;		/* GPS time in the week */
	s32 lat, lon;		/* 1e-7 degrees */
	s32 height_mm;		/* above the WGS 84 ellipsoid */
	s32 speed_mm_s;
	s32 course;		/* 0.01 degrees */
	u16 pdop, hdop, vdop;	/* 0.01 */
};

/* Everything the floating-point code needs; too large for the stack */
struct dubhe_pvt {
	struct dubhe_smooth smooth[DUBHE_NUM_SV];
	double pos[3];
	bool have_pos;
	struct {
		double pos[3], vel[3], clk, clk_rate, pr, rate, weight;
		double row[4], res;
		bool ok;
	} s[DUBHE_MAX_OBS];
	double n[4][8];
};

struct dubhe_channel {
	u8 history[DUBHE_HISTORY_BITS];
	u16 pos;
	u32 num_bits;		/* since the start of the stream */
	u32 run;		/* since the last gap */
	u32 edge;		/* receiver time at the end of the last bit */
	u32 bit_msec;		/* the same while bits are being added */
	bool have_tow;
	bool have_candidate;
	s32 tow_offset;		/* GPS bit number in the week at stream start */
	s32 candidate;
	struct dubhe_eph next;	/* being collected */
	u8 next_mask;
	u8 next_iode[3];
};

struct dubhe_nav {
	struct dubhe_channel ch[DUBHE_NUM_SV];
	struct dubhe_eph eph[DUBHE_NUM_SV];
	struct dubhe_iono iono;
	s8 leap_seconds;
	u16 week;		/* 0 while unknown */
	u32 week_bit;		/* when that was received */
	struct dubhe_obs obs[DUBHE_MAX_OBS];
	unsigned int num_obs;
	struct dubhe_fix fix;
	struct dubhe_pvt pvt;
	char nmea[DUBHE_NMEA_LEN];
};

void dubhe_nav_init(struct dubhe_nav *nav);
void dubhe_nav_restart(struct dubhe_nav *nav);
int dubhe_nav_update(struct dubhe_nav *nav, const u8 *msg, unsigned int len);

/* Floating point: only call this between kernel_fpu_begin() and _end() */
void dubhe_pvt_solve(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		     unsigned int num_obs, const struct dubhe_iono *iono,
		     struct dubhe_fix *fix);

#endif /* _GNSS_DUBHE_H */
