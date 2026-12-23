// SPDX-License-Identifier: GPL-2.0
/*
 * Marvell Dubhe GNSS receiver: navigation data and NMEA output
 *
 * The receiver passes on the raw navigation bits of each satellite along with
 * its measurements. Collect the GPS orbits and time from them, turn the
 * measurements into transmit times and report the solution as NMEA.
 */

#include <linux/bitops.h>
#include <linux/crc32.h>
#include <linux/fpu.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/string.h>
#include <linux/time.h>
#include <linux/unaligned.h>

#include "dubhe.h"

#define DUBHE_MEAS_HDR_LEN	48
#define DUBHE_MEAS_REC_LEN	72
#define DUBHE_SYSTEM_GPS	0
#define DUBHE_SYSTEM_GLONASS	1

#define GPS_EPOCH		315964800LL	/* 6 January 1980 */
#define GPS_WEEK_SECONDS	604800
#define GPS_WEEK_BITS		(GPS_WEEK_SECONDS * 50)
/* Weeks are sent modulo 1024. This one is in January 2026. */
#define GPS_MIN_WEEK		2400
#define GPS_LEAP_SECONDS	18
/* Times are 6 s apart, and bits arrive up to a second late, in ms */
#define GPS_TIME_TOLERANCE	2500
#define GPS_PREAMBLE		0x8b
/* Something is wrong with the host clock if it is off by more, in ms */
#define GPS_TIME_MAX_ERROR	60000
#define GPS_EPH_MAX_AGE		(4 * 3600)
/* Older orbits still give the Doppler shift to within 1 Hz */
#define GPS_PREDICT_MAX_AGE	(28 * 3600)
/* How long the last position tells which millisecond a signal belongs to */
#define GPS_REF_MAX_AGE_MS	(4 * 3600 * 1000)
#define GPS_SAVED_MAX_AGE_MS	(24 * 3600 * 1000)

/* Limits for orbits from user space: 0.03, and 5000 and 5300 square root metres */
#define GPS_MAX_ECC		257698037
#define GPS_MIN_SQRTA		(5000U << 19)
#define GPS_MAX_SQRTA		(5300U << 19)
#define GPS_PAGE_IONO_UTC	56

#define GLO_DAY_MS		86400000
#define GLO_DAY_SYMBOLS		(GLO_DAY_MS / 10)
#define GLO_UTC_OFFSET_MS	(3 * 3600 * 1000)	/* Moscow time */
#define GLO_EPH_MAX_AGE		(30 * 60)
#define GLO_MARK_LEN		30
#define GLO_MARK		0x3e375096	/* 111110001101110101000010010110 */
#define GLO_STRING_BITS		85
#define GLO_CHECK_BITS		8
#define GLO_NMEA_OFFSET		64
/* Reports give the frequency channel, counted from one */
#define GLO_FREQ_OFFSET		8

/* NMEA has SBAS satellites from 33 on */
#define SBAS_NMEA_OFFSET	(-87)
#define SBAS_FIRST_SV		120

void dubhe_nav_init(struct dubhe_nav *nav)
{
	memset(nav, 0, sizeof(*nav));
	nav->leap_seconds = GPS_LEAP_SECONDS;
}

/* The receiver was off: tracking starts anew, but the orbits are still good */
void dubhe_nav_restart(struct dubhe_nav *nav)
{
	memset(nav->ch, 0, sizeof(nav->ch));
	memset(nav->glo, 0, sizeof(nav->glo));
	dubhe_sbas_restart(&nav->sbas);
	nav->pvt.tracking = false;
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

/* The time in the week according to the host clock, if there was a fix before */
static s32 host_time(const struct dubhe_nav *nav, s64 now)
{
	s32 time;

	div_s64_rem(now - nav->ref_now + nav->ref_tow_ms, DUBHE_MS_PER_WEEK,
		    &time);

	return time;
}

/* The host clock may have been set while the driver was not running */
static void correct_host_time(struct dubhe_nav *nav, s32 error)
{
	if (abs(error) < GPS_TIME_TOLERANCE)
		return;

	if (abs(error) < GPS_TIME_MAX_ERROR)
		nav->ref_now -= error;
	else
		nav->have_ref = false;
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
	s32 diff, error = 0;

	/* After a restart, the host clock still knows the time well enough */
	if (nav->have_ref) {
		error = (ch->num_bits + offset) % GPS_WEEK_BITS * 20 -
			host_time(nav, nav->now);
		if (error > DUBHE_MS_PER_WEEK / 2)
			error -= DUBHE_MS_PER_WEEK;
		else if (error < -DUBHE_MS_PER_WEEK / 2)
			error += DUBHE_MS_PER_WEEK;
		if (abs(error) < GPS_TIME_TOLERANCE)
			return true;
	}

	if (ch->have_candidate && ch->candidate == offset) {
		correct_host_time(nav, error);
		return true;
	}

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

/*
 * Check and unpack the string in the history. The data are sent as differences,
 * and every bit as two opposite symbols, followed by a fixed time mark. Bits are
 * numbered as in the ICD: 85 comes first, and 8 to 1 are the Hamming code.
 */
static bool glo_unpack_string(const struct dubhe_glo_channel *ch, u8 *bits)
{
	unsigned int i, code = 3, check = 0, parity = 0;
	u8 first, second, prev = 0, sym;
	u32 mark = 0;

#define SYMBOL(n) (ch->history[(ch->pos + (n)) % DUBHE_STRING_SYMBOLS])
	for (i = 0; i < GLO_MARK_LEN; i++)
		mark = mark << 1 | SYMBOL(2 * GLO_STRING_BITS + i);
	if (mark != GLO_MARK && mark != (~GLO_MARK & GENMASK(29, 0)))
		return false;

	for (i = 0; i < GLO_STRING_BITS; i++) {
		first = SYMBOL(2 * i);
		second = SYMBOL(2 * i + 1);
		if (first == second)
			return false;
		sym = first;
		bits[GLO_STRING_BITS - i] = i ? sym ^ prev : 0;
		prev = sym;
	}
#undef SYMBOL

	/* Data bits stand for the numbers that are not a power of two */
	for (i = GLO_CHECK_BITS + 1; i <= GLO_STRING_BITS; i++) {
		if (is_power_of_2(code))
			code++;
		if (bits[i])
			check ^= code;
		code++;
	}
	for (i = 1; i < GLO_CHECK_BITS; i++)
		check ^= bits[i] << (i - 1);
	for (i = 1; i <= GLO_STRING_BITS; i++)
		parity ^= bits[i];

	return !check && !parity;
}

static u32 glo_field(const u8 *bits, int high, int low)
{
	u32 val = 0;

	for (; high >= low; high--)
		val = val << 1 | bits[high];

	return val;
}

/* Signed values have a sign bit in front, not two's complement */
static s32 glo_sfield(const u8 *bits, int high, int low)
{
	s32 val = glo_field(bits, high - 1, low);

	return bits[high] ? -val : val;
}

static void glo_decode_string(struct dubhe_glo_channel *ch, const u8 *bits)
{
	struct dubhe_glo_eph *e = &ch->next;
	unsigned int num = glo_field(bits, 84, 81);
	s32 time;

	if (num < 1 || num > 4)
		return;

	if (num == 1) {
		/* This is the time at the start of the frame, 2 s ago */
		time = glo_field(bits, 76, 72) * 3600 +
		       glo_field(bits, 71, 66) * 60 + bits[65] * 30 + 2;
		ch->time_offset = time * 100 -
				  (s32)(ch->num_symbols % GLO_DAY_SYMBOLS);
		if (ch->time_offset < 0)
			ch->time_offset += GLO_DAY_SYMBOLS;
		ch->have_time = true;
		ch->next_mask = 0;
	}

	if (num <= 3) {
		e->pos[num - 1] = glo_sfield(bits, 35, 9);
		e->vel[num - 1] = glo_sfield(bits, 64, 41);
		e->acc[num - 1] = glo_sfield(bits, 40, 36);
	}

	switch (num) {
	case 2:
		e->unhealthy = bits[80];
		e->tb = glo_field(bits, 76, 70) * 900;
		break;
	case 3:
		e->unhealthy |= bits[65];
		e->gamma = glo_sfield(bits, 79, 69);
		break;
	case 4:
		e->tau = glo_sfield(bits, 80, 59);
		e->slot = glo_field(bits, 15, 11);
		break;
	}

	/* All four have to come from the same frame */
	if (ch->next_mask != BIT(num - 1) - 1) {
		ch->next_mask = 0;
		return;
	}
	ch->next_mask |= BIT(num - 1);
	if (num == 4) {
		e->valid = e->slot >= 1 && e->slot <= 24;
		ch->eph = *e;
		ch->next_mask = 0;
	}
}

static void glo_add_symbols(struct dubhe_glo_channel *ch, const u8 *rec)
{
	unsigned int num = min(rec[6], 128), i, skip = 0;
	u32 edge = get_unaligned_le32(rec + 20);
	s32 delta = edge - ch->edge, gap;
	u8 bits[GLO_STRING_BITS + 1];

	if (!num)
		return;

	/* After a longer gap this may be another satellite */
	gap = DIV_ROUND_CLOSEST(delta, 10);
	if (!ch->num_symbols || delta <= 0 || delta > 10000 ||
	    abs(delta - gap * 10) > 3) {
		memset(ch, 0, sizeof(*ch));
	} else {
		gap -= num;
		if (gap > 0) {
			ch->num_symbols += gap;
			ch->run = 0;
			ch->next_mask = 0;
		} else {
			skip = -gap;
		}
	}
	ch->edge = edge;

	for (i = skip; i < num; i++) {
		ch->history[ch->pos] = rec[32 + i / 8] >> (i % 8) & 1;
		ch->pos = (ch->pos + 1) % DUBHE_STRING_SYMBOLS;
		ch->num_symbols++;
		ch->run++;
		if (ch->run >= DUBHE_STRING_SYMBOLS &&
		    glo_unpack_string(ch, bits))
			glo_decode_string(ch, bits);
	}
}

/* GPS has to be there first, as this only gives the time of day */
static void glo_add_obs(struct dubhe_nav *nav, unsigned int idx, const u8 *rec,
			u32 msec)
{
	const struct dubhe_glo_channel *ch = &nav->glo[idx];
	const struct dubhe_glo_eph *eph = &ch->eph;
	s32 chips = (s16)get_unaligned_le16(rec + 14);
	struct dubhe_obs *obs;
	s32 time, age, n, diff;

	if (!nav->num_obs || nav->num_obs == DUBHE_MAX_OBS || !ch->have_time ||
	    !eph->valid || eph->unhealthy)
		return;

	n = msec - ch->edge;
	if (n < -100 || n > 100)
		return;

	time = (ch->num_symbols + ch->time_offset) % GLO_DAY_SYMBOLS * 10;
	age = abs(time / 1000 - eph->tb);
	if (min(age, GLO_DAY_MS / 1000 - age) > GLO_EPH_MAX_AGE)
		return;

	n = rec[7] * 1000 + chips * 1000 / 511 - n * 1000;
	n = DIV_ROUND_CLOSEST(n, 10000);
	time += rec[7] - 10 * n;

	/* Satellites are at most 30 ms apart, which gives the day as well */
	diff = time - GLO_UTC_OFFSET_MS + nav->leap_seconds * 1000 -
	       nav->obs[0].tx_ms % GLO_DAY_MS;
	diff %= GLO_DAY_MS;
	if (diff > GLO_DAY_MS / 2)
		diff -= GLO_DAY_MS;
	else if (diff < -GLO_DAY_MS / 2)
		diff += GLO_DAY_MS;
	if (abs(diff) > 50)
		return;

	obs = &nav->obs[nav->num_obs++];
	memset(obs, 0, sizeof(*obs));
	obs->glo = eph;
	obs->freq = (int)idx + 1 - GLO_FREQ_OFFSET;
	obs->sv = eph->slot + GLO_NMEA_OFFSET;
	obs->cn0 = min(get_unaligned_le16(rec + 12) / 10, 99);
	obs->tx_ms = nav->obs[0].tx_ms + diff;
	obs->glo_ms = time;
	obs->chips = chips;
	obs->frac = get_unaligned_le32(rec + 16) >> 1;
	/* In units five times as large as for GPS */
	obs->doppler = 5 * get_unaligned_le32(rec + 24);
	obs->msec = msec;
}

static void add_obs(struct dubhe_nav *nav, unsigned int idx, const u8 *rec,
		    u32 msec)
{
	const struct dubhe_channel *ch = &nav->ch[idx];
	const struct dubhe_eph *eph = &nav->eph[idx];
	s32 chips = (s16)get_unaligned_le16(rec + 14);
	struct dubhe_obs *obs;
	s32 time, age, n;

	if (nav->num_obs == DUBHE_MAX_OBS || !eph->valid || eph->health)
		return;

	/* The last bit ended just now; anything else is a corrupt report */
	n = msec - ch->edge;
	if (n < -100 || n > 100)
		return;

	/* Any other satellite will do for this rough check */
	time = ch->have_tow ? channel_time(ch) :
	       nav->have_ref ? host_time(nav, nav->now) : nav->fix.tow_ms;
	age = abs(time / 1000 - eph->toe * 16);
	if (min(age, GPS_WEEK_SECONDS - age) > GPS_EPH_MAX_AGE)
		return;

	/*
	 * The phase within the current bit is known, but not whether that bit
	 * has been passed on yet: the receiver clock tells.
	 */
	n = rec[7] * 1000 + chips * 1000 / 1023 - n * 1000;
	n = DIV_ROUND_CLOSEST(n, 20000);
	time = ch->have_tow ? time + rec[7] - 20 * n : rec[7];

	obs = &nav->obs[nav->num_obs++];
	memset(obs, 0, sizeof(*obs));
	obs->eph = eph;
	obs->partial = !ch->have_tow;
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

/* In units of 0.1 m */
static int nmea_height(struct dubhe_nav *nav, int len, s32 height)
{
	return nmea_add(nav, len, ",%s%u.%u,M", height < 0 ? "-" : "",
			abs(height) / 10, abs(height) % 10);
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

struct dubhe_view {
	u8 sv;
	u8 cn0;
};

static int nmea_active(struct dubhe_nav *nav, int len, const char *talker,
		       bool glonass)
{
	const struct dubhe_fix *fix = &nav->fix;
	unsigned int i, num = 0;
	int start = len;

	len = nmea_add(nav, len, "$%sGSA,A,%c", talker, fix->valid ? '3' : '1');
	for (i = 0; i < nav->num_obs && num < 12; i++) {
		if (!fix->valid || !nav->obs[i].used ||
		    !!nav->obs[i].glo != glonass)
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

	return nmea_end(nav, start, len);
}

static int nmea_view(struct dubhe_nav *nav, int len, const char *talker,
		     const struct dubhe_view *view, unsigned int num)
{
	unsigned int i, j;
	int start = len;

	for (i = 0; i < num; i++) {
		if (i % 4 == 0) {
			start = len;
			len = nmea_add(nav, len, "$%sGSV,%u,%u,%02u", talker,
				       DIV_ROUND_UP(num, 4), i / 4 + 1, num);
		}
		for (j = 0; j < nav->num_obs; j++)
			if (nav->obs[j].sv == view[i].sv)
				break;
		if (nav->fix.valid && j < nav->num_obs)
			len = nmea_add(nav, len, ",%02u,%02d,%03d,%02u",
				       view[i].sv,
				       max(nav->obs[j].elevation, 0),
				       nav->obs[j].azimuth, view[i].cn0);
		else
			len = nmea_add(nav, len, ",%02u,,,%02u", view[i].sv,
				       view[i].cn0);
		if (i % 4 == 3 || i == num - 1)
			len = nmea_end(nav, start, len);
	}

	return len;
}

static int nmea_report(struct dubhe_nav *nav, const struct dubhe_view *gps,
		       unsigned int num_gps, const struct dubhe_view *glo,
		       unsigned int num_glo)
{
	const struct dubhe_fix *fix = &nav->fix;
	char time[16] = "", date[8] = "";
	const char *talker = "GP";
	unsigned int i;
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

		for (i = 0; i < nav->num_obs; i++)
			if (nav->obs[i].used && nav->obs[i].glo)
				talker = "GN";
	}

	len = nmea_add(nav, len, "$%sGGA,%s", talker, time);
	len = nmea_position(nav, len);
	if (fix->valid) {
		s32 geoid = dubhe_geoid_height(fix->lat, fix->lon);

		len = nmea_add(nav, len, ",%c,%02u,%u.%02u",
			       fix->corrected ? '2' : '1', fix->num_used,
			       fix->hdop / 100, fix->hdop % 100);
		/* Above the sea, and the sea above the ellipsoid */
		geoid = DIV_ROUND_CLOSEST(geoid, 100);
		len = nmea_height(nav, len, fix->height_mm / 100 - geoid);
		len = nmea_height(nav, len, geoid);
		len = nmea_add(nav, len, ",,");
	} else {
		len = nmea_add(nav, len, ",0,00,,,M,,M,,");
	}
	len = nmea_end(nav, 0, len);

	/* With both systems in use there is one of these for each */
	len = nmea_active(nav, len, talker, false);
	if (talker[1] == 'N')
		len = nmea_active(nav, len, talker, true);

	len = nmea_view(nav, len, "GP", gps, num_gps);
	len = nmea_view(nav, len, "GL", glo, num_glo);

	start = len;
	len = nmea_add(nav, len, "$%sRMC,%s,%c", talker, time,
		       fix->valid ? 'A' : 'V');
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
	len = nmea_add(nav, len, ",%s,,,%c", date,
		       !fix->valid ? 'N' : fix->corrected ? 'D' : 'A');

	return nmea_end(nav, start, len);
}

/* Correct what SBAS knows about, and drop satellites that it warns of */
static void apply_sbas(struct dubhe_nav *nav)
{
	unsigned int i, num = 0;

	dubhe_sbas_set_time(&nav->sbas, nav->now);
	for (i = 0; i < nav->num_obs; i++)
		if (dubhe_sbas_correct(&nav->sbas, &nav->obs[i], nav->now))
			nav->obs[num++] = nav->obs[i];
	nav->num_obs = num;
}

static bool sbas_in_view(const struct dubhe_nav *nav, u8 sv)
{
	unsigned int i;

	for (i = 0; i < DUBHE_SBAS_CHANNELS; i++)
		if (nav->sbas.ch[i].sv == sv)
			return dubhe_sbas_active(&nav->sbas.ch[i], nav->now);

	return false;
}

/**
 * dubhe_nav_update - handle one second of measurements
 * @nav: navigation state
 * @msg: measurement message
 * @len: its length
 * @now: time in ms from a clock that never stops
 *
 * Return: the length of the NMEA sentences in @nav->nmea
 */
int dubhe_nav_update(struct dubhe_nav *nav, const u8 *msg, unsigned int len,
		     s64 now)
{
	struct dubhe_view gps[DUBHE_NUM_SV + DUBHE_SBAS_CHANNELS];
	struct dubhe_view glo[DUBHE_NUM_GLO];
	const u8 *glo_rec[DUBHE_NUM_GLO] = {};
	unsigned int pos, num_gps = 0, num_glo = 0, idx;
	u32 msec = get_unaligned_le32(msg + 8), seen = 0, sbas_seen = 0;
	const u8 *rec;

	nav->now = now;
	nav->num_obs = 0;
	for (pos = DUBHE_MEAS_HDR_LEN; pos + DUBHE_MEAS_REC_LEN <= len;
	     pos += DUBHE_MEAS_REC_LEN) {
		rec = msg + pos;
		idx = rec[0] - 1;

		/* Satellites are reported twice; the first one is enough */
		if (rec[4] == DUBHE_SYSTEM_GLONASS && idx < DUBHE_NUM_GLO &&
		    !glo_rec[idx])
			glo_rec[idx] = rec;

		/* SBAS counts as GPS; its symbols come in another message */
		if (rec[4] == DUBHE_SYSTEM_GPS && sbas_in_view(nav, rec[0]) &&
		    !(sbas_seen & BIT(rec[0] - SBAS_FIRST_SV))) {
			sbas_seen |= BIT(rec[0] - SBAS_FIRST_SV);
			gps[num_gps].sv = rec[0] + SBAS_NMEA_OFFSET;
			gps[num_gps++].cn0 =
				min(get_unaligned_le16(rec + 12) / 10, 99);
			continue;
		}
		if (rec[4] != DUBHE_SYSTEM_GPS || idx >= DUBHE_NUM_SV ||
		    seen & BIT(idx))
			continue;
		seen |= BIT(idx);

		if (!rec[6])
			continue;
		add_bits(nav, idx, rec);
		add_obs(nav, idx, rec, msec);

		gps[num_gps].sv = rec[0];
		gps[num_gps++].cn0 = min(get_unaligned_le16(rec + 12) / 10, 99);
	}
	kernel_fpu_begin();
	nav->num_obs = dubhe_pvt_resolve(&nav->pvt, nav->have_ref &&
					 now - nav->ref_now < GPS_REF_MAX_AGE_MS,
					 nav->obs, nav->num_obs);
	kernel_fpu_end();
	unwrap_times(nav);
	apply_sbas(nav);

	for (idx = 0; idx < DUBHE_NUM_GLO; idx++) {
		rec = glo_rec[idx];
		if (!rec || !rec[6])
			continue;
		glo_add_symbols(&nav->glo[idx], rec);
		glo_add_obs(nav, idx, rec, msec);

		/* The slot number is only known from the orbit */
		if (!nav->glo[idx].eph.valid)
			continue;
		glo[num_glo].sv = nav->glo[idx].eph.slot + GLO_NMEA_OFFSET;
		glo[num_glo++].cn0 = min(get_unaligned_le16(rec + 12) / 10, 99);
	}

	kernel_fpu_begin();
	dubhe_pvt_solve(&nav->pvt, nav->obs, nav->num_obs, &nav->iono,
			&nav->sbas, &nav->fix);
	kernel_fpu_end();

	/* Rounding and week wraps can leave this just outside the week */
	if (nav->fix.valid) {
		if (nav->fix.tow_ms >= DUBHE_MS_PER_WEEK)
			nav->fix.tow_ms -= DUBHE_MS_PER_WEEK;
		else if (nav->fix.tow_ms < 0)
			nav->fix.tow_ms += DUBHE_MS_PER_WEEK;

		nav->ref_tow_ms = nav->fix.tow_ms;
		nav->ref_now = now;
		nav->have_ref = true;
		nav->ref_rough = false;
	}

	return nmea_report(nav, gps, num_gps, glo, num_glo);
}

/**
 * dubhe_nav_symbols - handle one second of symbols from SBAS satellites
 * @nav: navigation state
 * @msg: message with the symbols
 * @len: its length
 * @now: as for dubhe_nav_update()
 */
void dubhe_nav_symbols(struct dubhe_nav *nav, const u8 *msg, unsigned int len,
		       s64 now)
{
	dubhe_sbas_set_time(&nav->sbas, now);
	dubhe_sbas_update(&nav->sbas, msg, len, now);
}

/**
 * dubhe_nav_predict - tell the receiver what to expect from the satellites
 * @nav: navigation state
 * @msec: receiver clock
 * @now: the same moment, as for dubhe_nav_update()
 * @attempt: how many predictions did not help so far; later ones are less strict
 * @msg: message to fill in, zeroed, with room for %DUBHE_MAX_PREDICT satellites
 *
 * This needs the position, time and orbits from before the receiver was off.
 *
 * Return: the number of satellites
 */
unsigned int dubhe_nav_predict(const struct dubhe_nav *nav, u32 msec, s64 now,
			       unsigned int attempt, u8 *msg)
{
	struct dubhe_prediction p;
	unsigned int i, num = 0;
	s32 tow_ms, age;
	bool ok;
	u8 *rec;

	if (!nav->have_ref)
		return 0;
	tow_ms = host_time(nav, now);

	for (i = 0; i < DUBHE_NUM_SV && num < DUBHE_MAX_PREDICT; i++) {
		const struct dubhe_eph *eph = &nav->eph[i];

		if (!eph->valid || eph->health)
			continue;
		age = abs(tow_ms / 1000 - eph->toe * 16);
		if (min(age, GPS_WEEK_SECONDS - age) > GPS_PREDICT_MAX_AGE)
			continue;

		kernel_fpu_begin();
		ok = dubhe_pvt_predict(&nav->pvt, eph, tow_ms,
				       div_s64(now - nav->ref_now, 1000),
				       nav->ref_rough, attempt, &p);
		kernel_fpu_end();
		if (!ok)
			continue;

		rec = msg + DUBHE_PREDICT_HDR_LEN + num++ * DUBHE_PREDICT_LEN;
		rec[0] = i + 1;
		rec[1] = DUBHE_SYSTEM_GPS;
		put_unaligned_le32(msec, rec + 4);
		put_unaligned_le32(p.range_dev, rec + 8);
		put_unaligned_le32(p.time_dev, rec + 12);
		put_unaligned_le32(p.code_dev, rec + 16);
		put_unaligned_le32(p.doppler, rec + 20);
		put_unaligned_le32(p.doppler_rate, rec + 24);
		put_unaligned_le32(p.doppler_rate, rec + 28);
		put_unaligned_le32(p.rate_dev, rec + 32);
		put_unaligned_le64(p.rx_time, rec + 40);
		put_unaligned_le64(p.tx_time, rec + 48);
	}
	put_unaligned_le32(num, msg + 20);

	return num;
}

static u32 saved_crc(const struct dubhe_saved *saved)
{
	size_t start = offsetofend(struct dubhe_saved, crc);

	return ~crc32_le(~0, (const u8 *)saved + start, sizeof(*saved) - start);
}

/**
 * dubhe_nav_save - collect what is worth keeping over a reboot
 * @nav: navigation state
 * @now: as for dubhe_nav_update()
 * @real: the same moment on a clock that keeps running while the host is off
 * @saved: where to put it, zeroed
 *
 * Return: false if there was no position yet
 */
bool dubhe_nav_save(const struct dubhe_nav *nav, s64 now, s64 real,
		    struct dubhe_saved *saved)
{
	if (!nav->have_ref)
		return false;

	saved->magic = DUBHE_SAVED_MAGIC;
	saved->ref_real = real - (now - nav->ref_now);
	saved->ref_tow_ms = nav->ref_tow_ms;
	saved->week_bit = nav->week_bit;
	saved->week = nav->week;
	saved->leap_seconds = nav->leap_seconds;
	memcpy(saved->pos, nav->pvt.ref_pos, sizeof(saved->pos));
	memcpy(&saved->drift, &nav->pvt.ref_drift, sizeof(saved->drift));
	saved->iono = nav->iono;
	memcpy(saved->eph, nav->eph, sizeof(saved->eph));
	saved->crc = saved_crc(saved);

	return true;
}

static bool newer_orbit(const struct dubhe_eph *a, const struct dubhe_eph *b)
{
	s32 diff = (a->toe - b->toe) * 16;

	/* The reference times are in the week, which may just have ended */
	if (diff > GPS_WEEK_SECONDS / 2)
		diff -= GPS_WEEK_SECONDS;
	else if (diff < -GPS_WEEK_SECONDS / 2)
		diff += GPS_WEEK_SECONDS;

	return diff > 0;
}

static bool fits(s32 val, unsigned int bits)
{
	return val >= -(1 << (bits - 1)) && val < 1 << (bits - 1);
}

/*
 * User space may have made this orbit: only take what a satellite can send, and
 * what is close to a GPS orbit, as the calculations rely on it.
 */
static void take_orbit(struct dubhe_eph *eph, const struct dubhe_eph *new)
{
	if (*(const u8 *)&new->valid != 1 ||
	    new->toe < 0 || new->toe >= GPS_WEEK_SECONDS / 16 ||
	    new->toc < 0 || new->toc >= GPS_WEEK_SECONDS / 16 ||
	    new->ecc > GPS_MAX_ECC ||
	    new->sqrta < GPS_MIN_SQRTA || new->sqrta > GPS_MAX_SQRTA ||
	    !fits(new->tgd, 8) || !fits(new->af2, 8) || !fits(new->af1, 16) ||
	    !fits(new->af0, 22) || !fits(new->crs, 16) || !fits(new->dn, 16) ||
	    !fits(new->cuc, 16) || !fits(new->cus, 16) || !fits(new->cic, 16) ||
	    !fits(new->cis, 16) || !fits(new->crc, 16) || !fits(new->omd, 24) ||
	    !fits(new->idot, 14))
		return;

	if (!eph->valid || newer_orbit(new, eph))
		*eph = *new;
}

static bool saved_usable(const struct dubhe_saved *saved, s64 real)
{
	return saved->magic == DUBHE_SAVED_MAGIC &&
	       saved->crc == saved_crc(saved) &&
	       *(const u8 *)&saved->iono.valid <= 1 &&
	       saved->ref_real <= real &&
	       saved->ref_real >= real - GPS_SAVED_MAX_AGE_MS &&
	       saved->ref_tow_ms >= 0 && saved->ref_tow_ms < DUBHE_MS_PER_WEEK;
}

static bool restore_position(struct dubhe_nav *nav, s64 now, s64 real,
			     const struct dubhe_saved *saved)
{
	bool ok;

	kernel_fpu_begin();
	ok = dubhe_pvt_restore(&nav->pvt, saved->pos, saved->drift);
	kernel_fpu_end();
	if (!ok)
		return false;

	nav->ref_now = now - (real - saved->ref_real);
	nav->ref_tow_ms = saved->ref_tow_ms;
	nav->ref_rough = true;
	nav->have_ref = true;

	return true;
}

/**
 * dubhe_nav_restore - start with what was known before a reboot
 * @nav: navigation state, which is initialized
 * @now: as for dubhe_nav_update()
 * @real: as for dubhe_nav_save()
 * @saved: the result of dubhe_nav_save()
 *
 * Return: false if the data are damaged or too old
 */
bool dubhe_nav_restore(struct dubhe_nav *nav, s64 now, s64 real,
		       const struct dubhe_saved *saved)
{
	unsigned int i;

	if (!saved_usable(saved, real))
		return false;

	dubhe_nav_init(nav);
	if (!restore_position(nav, now, real, saved))
		return false;

	nav->week_bit = saved->week_bit;
	nav->week = saved->week;
	nav->leap_seconds = saved->leap_seconds;
	nav->iono = saved->iono;
	for (i = 0; i < DUBHE_NUM_SV; i++)
		take_orbit(&nav->eph[i], &saved->eph[i]);

	return true;
}

/**
 * dubhe_nav_assist - add newer data while the receiver is running
 * @nav: navigation state
 * @now: as for dubhe_nav_update()
 * @real: as for dubhe_nav_save()
 * @saved: as for dubhe_nav_restore()
 *
 * Only takes what is newer than what is known already, and leaves the position
 * alone while there is one.
 *
 * Return: false if the data are damaged or too old
 */
bool dubhe_nav_assist(struct dubhe_nav *nav, s64 now, s64 real,
		      const struct dubhe_saved *saved)
{
	unsigned int i;

	if (!saved_usable(saved, real))
		return false;

	if (!nav->pvt.tracking &&
	    (!nav->have_ref || now - (real - saved->ref_real) > nav->ref_now) &&
	    !restore_position(nav, now, real, saved))
		return false;

	if (!nav->week) {
		nav->week = saved->week;
		nav->week_bit = saved->week_bit;
		nav->leap_seconds = saved->leap_seconds;
	}
	if (!nav->iono.valid)
		nav->iono = saved->iono;

	for (i = 0; i < DUBHE_NUM_SV; i++)
		take_orbit(&nav->eph[i], &saved->eph[i]);

	return true;
}
