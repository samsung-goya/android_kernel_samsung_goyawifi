/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Marvell Dubhe GNSS receiver: navigation data and position solution
 */

#ifndef _GNSS_DUBHE_H
#define _GNSS_DUBHE_H

#include <linux/types.h>

#define DUBHE_NUM_SV		32
#define DUBHE_NUM_GLO		14	/* frequency channels -7 to 6 */
#define DUBHE_MAX_OBS		24
#define DUBHE_MS_PER_WEEK	604800000

#define DUBHE_SUBFRAME_BITS	300
/* Checking a subframe needs the last two bits of the one before it */
#define DUBHE_HISTORY_BITS	(DUBHE_SUBFRAME_BITS + 2)

/* A GLONASS string takes 2 s, and is sent as 200 symbols of 10 ms */
#define DUBHE_STRING_SYMBOLS	200

#define DUBHE_NMEA_LEN		2048

/* Satellite predictions, as sent to the receiver */
#define DUBHE_PREDICT_HDR_LEN	24
#define DUBHE_PREDICT_LEN	56
#define DUBHE_MAX_PREDICT	12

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

/* GLONASS orbit and clock, as transmitted (see the GLONASS ICD) */
struct dubhe_glo_eph {
	bool valid;
	bool unhealthy;
	u8 slot;
	s32 tb;			/* reference time, seconds of the Moscow day */
	s32 pos[3], vel[3], acc[3];
	s32 gamma, tau;
};

struct dubhe_iono {
	bool valid;
	s8 alpha[4];
	s8 beta[4];
};

struct dubhe_obs {
	const struct dubhe_eph *eph;		/* one of these two is set */
	const struct dubhe_glo_eph *glo;
	bool partial;		/* only the time within a bit is known */
	s8 freq;		/* GLONASS frequency channel */
	u8 sv;			/* number used in NMEA */
	u8 cn0;			/* dB-Hz */
	s32 tx_ms;		/* transmit time in the GPS week, whole part */
	s32 glo_ms;		/* the same in the Moscow day */
	s32 chips;		/* and the rest, in chips and 2^-30 chips */
	s32 frac;
	s32 doppler;		/* 2^-21 cycles per ms */
	u32 msec;		/* receiver clock */
	/* Results */
	bool used;
	s16 elevation;		/* degrees */
	s16 azimuth;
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

#define DUBHE_NUM_STATES	9

/* Everything the floating-point code needs; too large for the stack */
struct dubhe_pvt {
	/*
	 * Tracking filter: position, velocity, clock error, clock drift and
	 * the delay of GLONASS relative to GPS, in metres and seconds
	 */
	bool tracking;
	u8 misfits;
	u32 msec;
	/* Position and clock drift at the last fix */
	bool have_ref;
	double ref_pos[3];
	double ref_drift;
	double x[DUBHE_NUM_STATES];
	double p[DUBHE_NUM_STATES][DUBHE_NUM_STATES];
	/* Scratch space for each satellite */
	struct {
		double pos[3], vel[3], clk, clk_rate, pr, rate;
		double range, up, row[4], res, weight, var;
		bool ok;
	} s[DUBHE_MAX_OBS];
	double n[4][8];
};

/* What to expect from a satellite; bit patterns of floating-point numbers */
struct dubhe_prediction {
	u32 range_dev;		/* metres, but a whole number */
	u32 time_dev;		/* seconds */
	u32 code_dev;
	u32 doppler;		/* Hz */
	u32 doppler_rate;	/* Hz/s */
	u32 rate_dev;		/* m/s */
	u64 rx_time;		/* seconds in the week */
	u64 tx_time;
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

struct dubhe_glo_channel {
	u8 history[DUBHE_STRING_SYMBOLS];
	u8 pos;
	u32 num_symbols;
	u32 run;
	u32 edge;
	bool have_time;
	s32 time_offset;	/* symbol number in the day at stream start */
	struct dubhe_glo_eph next;
	struct dubhe_glo_eph eph;
	u8 next_mask;
};

struct dubhe_nav {
	struct dubhe_channel ch[DUBHE_NUM_SV];
	struct dubhe_eph eph[DUBHE_NUM_SV];
	struct dubhe_glo_channel glo[DUBHE_NUM_GLO];
	struct dubhe_iono iono;
	s8 leap_seconds;
	u16 week;		/* 0 while unknown */
	u32 week_bit;		/* when that was received */
	struct dubhe_obs obs[DUBHE_MAX_OBS];
	unsigned int num_obs;
	struct dubhe_fix fix;
	s64 now;		/* host clock in ms, runs while the receiver is off */
	bool have_ref;
	bool ref_rough;		/* off by seconds, from the real-time clock */
	s64 ref_now;		/* host clock at the last fix */
	s32 ref_tow_ms;		/* and the time in the week then */
	struct dubhe_pvt pvt;
	char nmea[DUBHE_NMEA_LEN];
};

#define DUBHE_SAVED_MAGIC	0x31424844	/* "DHB1", change with the layout */

/* What is worth keeping over a reboot */
struct dubhe_saved {
	u32 magic;
	u32 crc;		/* of everything after this */
	s64 ref_real;		/* real-time clock at the last fix, in ms */
	s32 ref_tow_ms;
	u32 week_bit;
	u16 week;
	s8 leap_seconds;
	u8 reserved[5];
	u64 pos[3];		/* bit patterns of doubles */
	u64 drift;
	struct dubhe_iono iono;
	u8 reserved2[7];
	struct dubhe_eph eph[DUBHE_NUM_SV];
};

void dubhe_nav_init(struct dubhe_nav *nav);
void dubhe_nav_restart(struct dubhe_nav *nav);
int dubhe_nav_update(struct dubhe_nav *nav, const u8 *msg, unsigned int len,
		     s64 now);
unsigned int dubhe_nav_predict(const struct dubhe_nav *nav, u32 msec, s64 now,
			       unsigned int attempt, u8 *msg);
bool dubhe_nav_save(const struct dubhe_nav *nav, s64 now, s64 real,
		    struct dubhe_saved *saved);
bool dubhe_nav_restore(struct dubhe_nav *nav, s64 now, s64 real,
		       const struct dubhe_saved *saved);
bool dubhe_nav_assist(struct dubhe_nav *nav, s64 now, s64 real,
		      const struct dubhe_saved *saved);

s32 dubhe_geoid_height(s32 lat, s32 lon);

/* Floating point: only call these between kernel_fpu_begin() and _end() */
unsigned int dubhe_pvt_resolve(const struct dubhe_pvt *pvt, bool pos_ok,
			       struct dubhe_obs *obs, unsigned int num_obs);
void dubhe_pvt_solve(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		     unsigned int num_obs, const struct dubhe_iono *iono,
		     struct dubhe_fix *fix);
bool dubhe_pvt_predict(const struct dubhe_pvt *pvt, const struct dubhe_eph *eph,
		       s32 tow_ms, u32 age, bool rough, unsigned int attempt,
		       struct dubhe_prediction *out);
bool dubhe_pvt_restore(struct dubhe_pvt *pvt, const u64 *pos, u64 drift);

#endif /* _GNSS_DUBHE_H */
