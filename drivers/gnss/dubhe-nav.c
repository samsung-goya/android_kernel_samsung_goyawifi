// SPDX-License-Identifier: GPL-2.0
/*
 * Marvell Dubhe GNSS receiver: navigation data and NMEA output
 *
 * The receiver passes on the raw navigation bits of each satellite along with
 * its measurements. Collect the GPS orbits and time from them, turn the
 * measurements into transmit times and report the solution as NMEA.
 */

#include <linux/bitops.h>
#include <linux/fpu.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/string.h>
#include <linux/time.h>
#include <linux/unaligned.h>

#include "dubhe.h"

#define DUBHE_MEAS_HDR_LEN	48
#define DUBHE_MEAS_REC_LEN	72
#define DUBHE_SYSTEM_GPS	0

#define GPS_EPOCH		315964800LL	/* 6 January 1980 */
#define GPS_WEEK_SECONDS	604800
#define GPS_WEEK_BITS		(GPS_WEEK_SECONDS * 50)
/* Weeks are sent modulo 1024. This one is in January 2026. */
#define GPS_MIN_WEEK		2400
#define GPS_LEAP_SECONDS	18
#define GPS_PREAMBLE		0x8b
#define GPS_EPH_MAX_AGE		(4 * 3600)
#define GPS_PAGE_IONO_UTC	56

void dubhe_nav_init(struct dubhe_nav *nav)
{
	memset(nav, 0, sizeof(*nav));
	nav->leap_seconds = GPS_LEAP_SECONDS;
}

/* The receiver was off: tracking starts anew, but the orbits are still good */
void dubhe_nav_restart(struct dubhe_nav *nav)
{
	memset(nav->ch, 0, sizeof(nav->ch));
	memset(nav->pvt.smooth, 0, sizeof(nav->pvt.smooth));
	nav->fix.valid = false;
}

static u32 history_bits(const struct dubhe_channel *ch, unsigned int start,
			unsigned int num)
{
	unsigned int i, pos = ch->pos + start;
	u32 val = 0;

	for (i = 0; i < num; i++, pos++)
		val = val << 1 | ch->history[pos % DUBHE_HISTORY_BITS];

	return val;
}

/*
 * Check and unpack the subframe in the history. Each word has 24 data bits and
 * 6 parity bits, and is inverted if the last bit of the word before it is set.
 */
static bool unpack_subframe(const struct dubhe_channel *ch, u32 *words)
{
	static const u32 masks[6] = {
		0xec7cd2, 0x763e69, 0xbb1f34, 0x5d8f9a, 0xaec7cd, 0x2dea27,
	};
	u32 prev = history_bits(ch, 0, 2), word, data, parity;
	unsigned int i, j;

	data = history_bits(ch, 2, 8);
	if ((prev & 1 ? data ^ 0xff : data) != GPS_PREAMBLE)
		return false;

	for (i = 0; i < 10; i++) {
		word = history_bits(ch, 2 + 30 * i, 30);
		data = word >> 6;
		if (prev & 1)
			data ^= 0xffffff;

		parity = 0;
		for (j = 0; j < 6; j++) {
			/* D29 of the last word for bits 1, 3 and 6, else D30 */
			u32 bit = j == 0 || j == 2 || j == 5 ? prev >> 1 : prev;

			parity = parity << 1 |
				 ((hweight32(data & masks[j]) ^ bit) & 1);
		}
		if (parity != (word & 0x3f))
			return false;

		words[i] = data;
		prev = word & 3;
	}

	return true;
}

/* Words and bits are numbered from 1, as in the specification */
static u32 field(const u32 *words, int word, int bit, int num)
{
	return words[word - 1] >> (25 - bit - num) & GENMASK(num - 1, 0);
}

static s32 sfield(const u32 *words, int word, int bit, int num)
{
	return sign_extend32(field(words, word, bit, num), num - 1);
}

/* 32-bit values are split into the last 8 bits of a word and the next word */
static u32 long_field(const u32 *words, int word)
{
	return field(words, word, 17, 8) << 24 | words[word];
}

static void decode_orbit(struct dubhe_nav *nav, unsigned int idx,
			 const u32 *w, unsigned int id)
{
	struct dubhe_channel *ch = &nav->ch[idx];
	struct dubhe_eph *e = &ch->next;

	switch (id) {
	case 1:
		e->week = field(w, 3, 1, 10);
		while (e->week < GPS_MIN_WEEK)
			e->week += 1024;
		e->health = field(w, 3, 17, 6);
		e->tgd = sfield(w, 7, 17, 8);
		ch->next_iode[0] = field(w, 8, 1, 8);
		e->toc = field(w, 8, 9, 16);
		e->af2 = sfield(w, 9, 1, 8);
		e->af1 = sfield(w, 9, 9, 16);
		e->af0 = sfield(w, 10, 1, 22);
		nav->week = e->week;
		nav->week_bit = ch->num_bits + ch->tow_offset;
		break;
	case 2:
		ch->next_iode[1] = field(w, 3, 1, 8);
		e->crs = sfield(w, 3, 9, 16);
		e->dn = sfield(w, 4, 1, 16);
		e->m0 = long_field(w, 4);
		e->cuc = sfield(w, 6, 1, 16);
		e->ecc = long_field(w, 6);
		e->cus = sfield(w, 8, 1, 16);
		e->sqrta = long_field(w, 8);
		e->toe = field(w, 10, 1, 16);
		break;
	case 3:
		e->cic = sfield(w, 3, 1, 16);
		e->om0 = long_field(w, 3);
		e->cis = sfield(w, 5, 1, 16);
		e->i0 = long_field(w, 5);
		e->crc = sfield(w, 7, 1, 16);
		e->w = long_field(w, 7);
		e->omd = sfield(w, 9, 1, 24);
		ch->next_iode[2] = field(w, 10, 1, 8);
		e->idot = sfield(w, 10, 9, 14);
		break;
	}

	ch->next_mask |= BIT(id - 1);
	if (ch->next_mask != 7 || ch->next_iode[0] != ch->next_iode[1] ||
	    ch->next_iode[0] != ch->next_iode[2])
		return;

	e->iode = ch->next_iode[0];
	e->valid = true;
	nav->eph[idx] = *e;
}

static void decode_iono_utc(struct dubhe_nav *nav, const u32 *w)
{
	struct dubhe_iono *iono = &nav->iono;

	iono->alpha[0] = sfield(w, 3, 9, 8);
	iono->alpha[1] = sfield(w, 3, 17, 8);
	iono->alpha[2] = sfield(w, 4, 1, 8);
	iono->alpha[3] = sfield(w, 4, 9, 8);
	iono->beta[0] = sfield(w, 4, 17, 8);
	iono->beta[1] = sfield(w, 5, 1, 8);
	iono->beta[2] = sfield(w, 5, 9, 8);
	iono->beta[3] = sfield(w, 5, 17, 8);
	iono->valid = true;

	nav->leap_seconds = sfield(w, 9, 1, 8);
}

/* Time in the week when the last bit received on a channel ended */
static s32 channel_time(const struct dubhe_channel *ch)
{
	return (ch->num_bits + ch->tow_offset) % GPS_WEEK_BITS * 20;
}

/* A wrong time would spoil everything, and chance can defeat the parity */
static bool confirm_time(struct dubhe_nav *nav, unsigned int idx, s32 offset)
{
	struct dubhe_channel *ch = &nav->ch[idx], *other;
	unsigned int i;
	s32 diff;

	if (ch->have_candidate && ch->candidate == offset)
		return true;

	for (i = 0; i < DUBHE_NUM_SV; i++) {
		other = &nav->ch[i];
		if (i == idx || !other->have_tow)
			continue;
		diff = (ch->num_bits + offset) % GPS_WEEK_BITS * 20 -
		       channel_time(other) - (s32)(ch->bit_msec - other->edge);
		if (abs(diff) < 200)
			return true;
	}

	ch->candidate = offset;
	ch->have_candidate = true;

	return false;
}

static void add_bit(struct dubhe_nav *nav, unsigned int idx, u8 bit)
{
	struct dubhe_channel *ch = &nav->ch[idx];
	u32 words[10], tow, id;
	s32 offset;

	ch->history[ch->pos] = bit;
	ch->pos = (ch->pos + 1) % DUBHE_HISTORY_BITS;
	ch->num_bits++;
	ch->run++;
	if (ch->run < DUBHE_HISTORY_BITS || !unpack_subframe(ch, words))
		return;

	/* The time is that of the start of the next subframe, which is now */
	tow = field(words, 2, 1, 17);
	id = field(words, 2, 20, 3);
	if (tow >= GPS_WEEK_SECONDS / 6 || !id || id > 5)
		return;

	offset = (s32)(tow * DUBHE_SUBFRAME_BITS) -
		 (s32)(ch->num_bits % GPS_WEEK_BITS);
	if (offset < 0)
		offset += GPS_WEEK_BITS;

	if (!ch->have_tow || ch->tow_offset != offset) {
		if (!confirm_time(nav, idx, offset))
			return;
		ch->tow_offset = offset;
		ch->have_tow = true;
	}

	if (id <= 3)
		decode_orbit(nav, idx, words, id);
	else if (id == 4 && field(words, 3, 3, 6) == GPS_PAGE_IONO_UTC)
		decode_iono_utc(nav, words);
}

static void add_bits(struct dubhe_nav *nav, unsigned int idx, const u8 *rec)
{
	struct dubhe_channel *ch = &nav->ch[idx];
	unsigned int num = min(rec[6], 128), i, skip = 0;
	u32 edge = get_unaligned_le32(rec + 20);
	s32 delta = edge - ch->edge, gap;

	if (!num)
		return;

	gap = DIV_ROUND_CLOSEST(delta, 20);
	if (!ch->num_bits || delta <= 0 || delta > 10000 ||
	    abs(delta - gap * 20) > 5) {
		memset(ch, 0, sizeof(*ch));
	} else {
		gap -= num;
		if (gap > 0) {
			ch->num_bits += gap;
			ch->run = 0;
		} else {
			skip = -gap;
		}
	}

	for (i = skip; i < num; i++) {
		ch->bit_msec = edge - (num - 1 - i) * 20;
		add_bit(nav, idx, rec[32 + i / 8] >> (i % 8) & 1);
	}
	ch->edge = edge;
}

static void add_obs(struct dubhe_nav *nav, unsigned int idx, const u8 *rec,
		    u32 msec)
{
	const struct dubhe_channel *ch = &nav->ch[idx];
	const struct dubhe_eph *eph = &nav->eph[idx];
	s32 chips = (s16)get_unaligned_le16(rec + 14);
	struct dubhe_obs *obs;
	s32 time, age, n;

	if (nav->num_obs == DUBHE_MAX_OBS || !ch->have_tow || !eph->valid ||
	    eph->health)
		return;

	/* The last bit ended just now; anything else is a corrupt report */
	n = msec - ch->edge;
	if (n < -100 || n > 100)
		return;

	time = channel_time(ch);
	age = abs(time / 1000 - eph->toe * 16);
	if (min(age, GPS_WEEK_SECONDS - age) > GPS_EPH_MAX_AGE)
		return;

	/*
	 * The phase within the current bit is known, but not whether that bit
	 * has been passed on yet: the receiver clock tells.
	 */
	n = rec[7] * 1000 + chips * 1000 / 1023 - n * 1000;
	n = DIV_ROUND_CLOSEST(n, 20000);
	time += rec[7] - 20 * n;

	obs = &nav->obs[nav->num_obs++];
	memset(obs, 0, sizeof(*obs));
	obs->eph = eph;
	obs->sv = idx + 1;
	obs->cn0 = min(get_unaligned_le16(rec + 12) / 10, 99);
	obs->tx_ms = time;
	obs->chips = chips;
	obs->frac = get_unaligned_le32(rec + 16);
	obs->doppler = get_unaligned_le32(rec + 24);
	obs->msec = msec;
}

/* Close to the end of the week, satellites may be on either side of it */
static void unwrap_times(struct dubhe_nav *nav)
{
	unsigned int i;

	for (i = 1; i < nav->num_obs; i++) {
		s32 diff = nav->obs[i].tx_ms - nav->obs[0].tx_ms;

		if (diff > DUBHE_MS_PER_WEEK / 2)
			nav->obs[i].tx_ms -= DUBHE_MS_PER_WEEK;
		else if (diff < -DUBHE_MS_PER_WEEK / 2)
			nav->obs[i].tx_ms += DUBHE_MS_PER_WEEK;
	}
}

__printf(3, 4)
static int nmea_add(struct dubhe_nav *nav, int len, const char *fmt, ...)
{
	va_list args;

	va_start(args, fmt);
	len += vscnprintf(nav->nmea + len, sizeof(nav->nmea) - len, fmt, args);
	va_end(args);

	return len;
}

static int nmea_end(struct dubhe_nav *nav, int start, int len)
{
	u8 sum = 0;
	int i;

	for (i = start + 1; i < len; i++)
		sum ^= nav->nmea[i];

	return nmea_add(nav, len, "*%02X\r\n", sum);
}

static int nmea_angle(struct dubhe_nav *nav, int len, s32 angle, int digits,
		      const char *dirs)
{
	u32 a = abs(angle), min = a % 10000000 * 6;

	return nmea_add(nav, len, ",%0*u%02u.%05u,%c", digits, a / 10000000,
			min / 1000000, min % 1000000 / 10, dirs[angle < 0]);
}

static int nmea_position(struct dubhe_nav *nav, int len)
{
	if (!nav->fix.valid)
		return nmea_add(nav, len, ",,,,");

	len = nmea_angle(nav, len, nav->fix.lat, 2, "NS");

	return nmea_angle(nav, len, nav->fix.lon, 3, "EW");
}

/* UTC in units of 10 ms since 1970; without a week only the time is right */
static s64 utc_time(const struct dubhe_nav *nav)
{
	s32 week = nav->week;
	s32 bit = nav->fix.tow_ms / 20;

	/* The week was last seen before the end of it */
	if (bit < (s32)(nav->week_bit % GPS_WEEK_BITS) - GPS_WEEK_BITS / 2)
		week++;

	return (GPS_EPOCH + (s64)week * GPS_WEEK_SECONDS -
		nav->leap_seconds) * 100 + (nav->fix.tow_ms + 5) / 10;
}

static int nmea_report(struct dubhe_nav *nav, const u8 *view_sv,
		       const u8 *view_cn0, unsigned int num_view)
{
	const struct dubhe_fix *fix = &nav->fix;
	char time[16] = "", date[8] = "";
	unsigned int i, j, num;
	int len = 0, start;

	if (fix->valid) {
		struct tm tm;
		u32 hundredths;
		s64 t;

		t = div_u64_rem(utc_time(nav), 100, &hundredths);
		time64_to_tm(t, 0, &tm);
		snprintf(time, sizeof(time), "%02u%02u%02u.%02u",
			 (u8)tm.tm_hour, (u8)tm.tm_min, (u8)tm.tm_sec,
			 (u8)hundredths);
		if (nav->week)
			snprintf(date, sizeof(date), "%02u%02u%02u",
				 (u8)tm.tm_mday, (u8)(tm.tm_mon + 1),
				 (u8)(tm.tm_year % 100));
	}

	/*
	 * There is no geoid model, so give the height above the ellipsoid and
	 * a separation of zero, which adds up to the right thing
	 */
	len = nmea_add(nav, len, "$GPGGA,%s", time);
	len = nmea_position(nav, len);
	if (fix->valid)
		len = nmea_add(nav, len, ",1,%02u,%u.%02u,%s%u.%u,M,0.0,M,,",
			       fix->num_used, fix->hdop / 100, fix->hdop % 100,
			       fix->height_mm < 0 ? "-" : "",
			       abs(fix->height_mm) / 1000,
			       abs(fix->height_mm) % 1000 / 100);
	else
		len = nmea_add(nav, len, ",0,00,,,M,,M,,");
	len = nmea_end(nav, 0, len);

	start = len;
	len = nmea_add(nav, len, "$GPGSA,A,%c", fix->valid ? '3' : '1');
	for (i = 0, num = 0; i < nav->num_obs; i++) {
		if (!fix->valid || !nav->obs[i].used)
			continue;
		len = nmea_add(nav, len, ",%02u", nav->obs[i].sv);
		num++;
	}
	for (; num < 12; num++)
		len = nmea_add(nav, len, ",");
	if (fix->valid)
		len = nmea_add(nav, len, ",%u.%02u,%u.%02u,%u.%02u",
			       fix->pdop / 100, fix->pdop % 100,
			       fix->hdop / 100, fix->hdop % 100,
			       fix->vdop / 100, fix->vdop % 100);
	else
		len = nmea_add(nav, len, ",,,");
	len = nmea_end(nav, start, len);

	for (i = 0; i < num_view; i++) {
		if (i % 4 == 0) {
			start = len;
			len = nmea_add(nav, len, "$GPGSV,%u,%u,%02u",
				       DIV_ROUND_UP(num_view, 4), i / 4 + 1,
				       num_view);
		}
		for (j = 0; j < nav->num_obs; j++)
			if (nav->obs[j].sv == view_sv[i])
				break;
		if (fix->valid && j < nav->num_obs)
			len = nmea_add(nav, len, ",%02u,%02d,%03d,%02u",
				       view_sv[i],
				       max(nav->obs[j].elevation, 0),
				       nav->obs[j].azimuth, view_cn0[i]);
		else
			len = nmea_add(nav, len, ",%02u,,,%02u", view_sv[i],
				       view_cn0[i]);
		if (i % 4 == 3 || i == num_view - 1)
			len = nmea_end(nav, start, len);
	}

	start = len;
	len = nmea_add(nav, len, "$GPRMC,%s,%c", time, fix->valid ? 'A' : 'V');
	len = nmea_position(nav, len);
	if (fix->valid) {
		u32 knots = min(fix->speed_mm_s, 2000000) * 1944U / 10000;

		len = nmea_add(nav, len, ",%u.%02u", knots / 100, knots % 100);
		/* The course means nothing when standing still */
		if (fix->speed_mm_s >= 500)
			len = nmea_add(nav, len, ",%u.%02u", fix->course / 100,
				       fix->course % 100);
		else
			len = nmea_add(nav, len, ",");
	} else {
		len = nmea_add(nav, len, ",,");
	}
	len = nmea_add(nav, len, ",%s,,,%c", date, fix->valid ? 'A' : 'N');

	return nmea_end(nav, start, len);
}

/**
 * dubhe_nav_update - handle one second of measurements
 * @nav: navigation state
 * @msg: measurement message
 * @len: its length
 *
 * Return: the length of the NMEA sentences in @nav->nmea
 */
int dubhe_nav_update(struct dubhe_nav *nav, const u8 *msg, unsigned int len)
{
	u8 view_sv[DUBHE_MAX_OBS], view_cn0[DUBHE_MAX_OBS];
	u32 msec = get_unaligned_le32(msg + 8), seen = 0;
	unsigned int pos, num_view = 0, idx;
	const u8 *rec;

	nav->num_obs = 0;
	for (pos = DUBHE_MEAS_HDR_LEN; pos + DUBHE_MEAS_REC_LEN <= len;
	     pos += DUBHE_MEAS_REC_LEN) {
		rec = msg + pos;
		idx = rec[0] - 1;

		/* Satellites are reported twice; the first one is enough */
		if (rec[4] != DUBHE_SYSTEM_GPS || idx >= DUBHE_NUM_SV ||
		    seen & BIT(idx))
			continue;
		seen |= BIT(idx);

		if (!rec[6])
			continue;
		add_bits(nav, idx, rec);
		add_obs(nav, idx, rec, msec);

		if (num_view < DUBHE_MAX_OBS) {
			view_sv[num_view] = rec[0];
			view_cn0[num_view++] =
				min(get_unaligned_le16(rec + 12) / 10, 99);
		}
	}

	unwrap_times(nav);
	kernel_fpu_begin();
	dubhe_pvt_solve(&nav->pvt, nav->obs, nav->num_obs, &nav->iono,
			&nav->fix);
	kernel_fpu_end();

	/* Rounding and week wraps can leave this just outside the week */
	if (nav->fix.valid) {
		if (nav->fix.tow_ms >= DUBHE_MS_PER_WEEK)
			nav->fix.tow_ms -= DUBHE_MS_PER_WEEK;
		else if (nav->fix.tow_ms < 0)
			nav->fix.tow_ms += DUBHE_MS_PER_WEEK;
	}

	return nmea_report(nav, view_sv, view_cn0, num_view);
}
