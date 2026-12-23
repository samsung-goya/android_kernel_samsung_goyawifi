// SPDX-License-Identifier: GPL-2.0
/*
 * Marvell Dubhe GNSS receiver: satellite-based augmentation (WAAS, EGNOS, ...)
 *
 * Geostationary satellites send corrections for the GPS orbits and clocks, and
 * a map of the ionosphere. The receiver passes on their symbols without
 * decoding them. The message format is described in RTCA DO-229.
 */

#include <linux/bitops.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "dubhe.h"

#define SBAS_MSG_HDR_LEN	12
#define SBAS_MSG_REC_LEN	72
#define SBAS_SYMBOLS		500	/* in each record: one second */
#define SBAS_FIRST_SV		120

/* A message takes a second, as 250 bits with two symbols each */
#define SBAS_MSG_BITS		250
#define SBAS_CRC_BITS		24
#define SBAS_CRC_POLY		0x864cfb
/* The decoder is unsure about this many bits at either end */
#define SBAS_MARGIN		64

/* Convolutional code: 64 states, two symbols from the last 7 bits */
#define SBAS_STATES		64
#define SBAS_CODE_1		0171
#define SBAS_CODE_2		0133
/* Cost of a wrong symbol in the search for the best match */
#define SBAS_COST_SYMBOL	2

#define SBAS_MAX_MISSES		60

/* How long to use what was received, in ms */
#define SBAS_SOURCE_AGE		60000
#define SBAS_FAST_AGE		60000
#define SBAS_LONG_AGE		360000
#define SBAS_DATA_AGE		600000

#define SBAS_DAY		86400

/*
 * Find the most likely @num bits with the Viterbi algorithm. These signals are
 * so weak that the receiver often slips by half a cycle, which inverts
 * everything after it. That is the same as inverting the state of the encoder,
 * so allow for it at any time, at a cost. The bits can come out inverted as a
 * whole.
 */
static void sbas_viterbi(struct dubhe_sbas *sbas, const u8 *symbols,
			 unsigned int num, unsigned int cost_flip)
{
	u16 metric[2][SBAS_STATES] = {}, *old = metric[0], *new = metric[1];
	unsigned int t, i, k, from, state, a, b, c[2], flip[2];
	u8 code[SBAS_STATES / 2], pair, invert = 0;

	for (i = 0; i < ARRAY_SIZE(code); i++)
		code[i] = (hweight8(2 * i & SBAS_CODE_1) & 1) << 1 |
			  (hweight8(2 * i & SBAS_CODE_2) & 1);

	for (t = 0; t < num; t++) {
		static const u8 cost[4] = { 0, SBAS_COST_SYMBOL,
					    SBAS_COST_SYMBOL,
					    2 * SBAS_COST_SYMBOL };

		pair = symbols[2 * t] << 1 | symbols[2 * t + 1];
		memset(sbas->from[t], 0, sizeof(sbas->from[t]));

		/*
		 * The newest bit is the highest one of the state, and the
		 * oldest is dropped. Both symbols depend on both of these bits,
		 * so changing one of them inverts the symbols.
		 */
		for (i = 0; i < SBAS_STATES / 2; i++) {
			for (k = 0; k < 2; k++) {
				state = 2 * i + k;
				a = old[state];
				b = old[state ^ (SBAS_STATES - 1)] + cost_flip;
				flip[k] = b < a ? 2 : 0;
				c[k] = min(a, b);
			}
			a = cost[code[i] ^ pair];
			b = 2 * SBAS_COST_SYMBOL - a;

			from = c[1] + b < c[0] + a;
			new[i] = from ? c[1] + b : c[0] + a;
			from |= flip[from];
			sbas->from[t][i / 16] |= from << (i % 16 * 2);

			from = c[1] + a < c[0] + b;
			new[i + 32] = from ? c[1] + a : c[0] + b;
			from |= flip[from];
			sbas->from[t][i / 16 + 2] |= from << (i % 16 * 2);
		}
		swap(old, new);
	}

	state = 0;
	for (i = 1; i < SBAS_STATES; i++)
		if (old[i] < old[state])
			state = i;

	while (t--) {
		sbas->bits[t] = (state >> 5) ^ invert;
		from = sbas->from[t][state / 16] >> (state % 16 * 2) & 3;
		state = (state << 1 & (SBAS_STATES - 1)) | (from & 1);
		if (from & 2) {
			state ^= SBAS_STATES - 1;
			invert ^= 1;
		}
	}
}

static u32 sbas_field(const u8 *bits, unsigned int start, unsigned int num)
{
	u32 val = 0;

	while (num--)
		val = val << 1 | bits[start++];

	return val;
}

static s32 sbas_sfield(const u8 *bits, unsigned int start, unsigned int num)
{
	return sign_extend32(sbas_field(bits, start, num), num - 1);
}

/* Check for a message at @bits, and turn it the right way up */
static bool sbas_check(u8 *bits)
{
	u32 crc = 0, preamble = sbas_field(bits, 0, 8);
	unsigned int i;
	u8 invert;

	/* Three of them take turns */
	if (preamble == 0x53 || preamble == 0x9a || preamble == 0xc6)
		invert = 0;
	else if (preamble == 0xac || preamble == 0x65 || preamble == 0x39)
		invert = 1;
	else
		return false;

	for (i = 0; i < SBAS_MSG_BITS - SBAS_CRC_BITS; i++) {
		crc ^= (u32)(bits[i] ^ invert) << 23;
		crc = crc & BIT(23) ? crc << 1 ^ SBAS_CRC_POLY : crc << 1;
		crc &= GENMASK(23, 0);
	}
	if (invert)
		crc ^= GENMASK(23, 0);
	if (crc != sbas_field(bits, i, SBAS_CRC_BITS))
		return false;

	for (i = 0; i < SBAS_MSG_BITS; i++)
		bits[i] ^= invert;

	return true;
}

/* The satellites that the following messages are about */
static void sbas_decode_mask(struct dubhe_sbas *sbas, const u8 *bits)
{
	u8 iodp = sbas_field(bits, 224, 2);
	unsigned int i;

	if (sbas->num_sats && iodp == sbas->iodp)
		return;

	memset(sbas->sat, 0, sizeof(sbas->sat));
	sbas->iodp = iodp;
	sbas->num_sats = 0;
	for (i = 0; i < 210 && sbas->num_sats < DUBHE_SBAS_SATS; i++)
		if (bits[14 + i])
			sbas->sat[sbas->num_sats++].sv = i + 1;
}

/* @num corrections, from satellite @first on, and then how good those are */
static void sbas_decode_fast(struct dubhe_sbas *sbas, const u8 *bits,
			     unsigned int first, unsigned int num,
			     unsigned int start, s64 now)
{
	unsigned int i;

	for (i = 0; i < num && first + i < sbas->num_sats; i++) {
		struct dubhe_sbas_sat *sat = &sbas->sat[first + i];

		sat->fast = sbas_sfield(bits, start + 12 * i, 12);
		sat->quality = sbas_field(bits, start + 12 * num + 4 * i, 4);
		sat->have_fast = true;
		sat->fast_time = now;
	}
}

/* Half a message with orbit and clock errors: one satellite, or two */
static void sbas_decode_long(struct dubhe_sbas *sbas, const u8 *bits, s64 now)
{
	bool velocity = bits[0];
	unsigned int i, k, idx;

	if (sbas_field(bits, 104, 2) != sbas->iodp)
		return;

	for (i = 0; i < (velocity ? 1 : 2); i++) {
		const u8 *b = bits + 1 + 51 * i;
		struct dubhe_sbas_sat *sat;

		idx = sbas_field(b, 0, 6);
		if (!idx || idx > sbas->num_sats)
			continue;
		sat = &sbas->sat[idx - 1];
		sat->iode = sbas_field(b, 6, 8);
		sat->velocity = velocity;
		for (k = 0; k < 3; k++) {
			if (velocity) {
				sat->pos[k] = sbas_sfield(b, 14 + 11 * k, 11);
				sat->vel[k] = sbas_sfield(b, 58 + 8 * k, 8);
			} else {
				sat->pos[k] = sbas_sfield(b, 14 + 9 * k, 9);
			}
		}
		if (velocity) {
			sat->af0 = sbas_sfield(b, 47, 11);
			sat->af1 = sbas_sfield(b, 82, 8);
			sat->time = sbas_field(b, 90, 13);
		} else {
			sat->af0 = sbas_sfield(b, 41, 10);
		}
		sat->have_long = true;
		sat->long_time = now;
	}
}

static void sbas_decode_grid_mask(struct dubhe_sbas *sbas, const u8 *bits)
{
	unsigned int i, band = sbas_field(bits, 18, 4);
	u8 iodi = sbas_field(bits, 22, 2);

	if (band >= DUBHE_SBAS_BANDS)
		return;

	if (iodi != sbas->iodi) {
		memset(sbas->band, 0, sizeof(sbas->band));
		memset(sbas->grid, 0, sizeof(sbas->grid));
		sbas->iodi = iodi;
	}

	sbas->band[band].num = 0;
	for (i = 0; i < DUBHE_SBAS_POINTS; i++)
		if (bits[24 + i])
			sbas->band[band].point[sbas->band[band].num++] = i;
}

/*
 * Find grid point @point of a band. Bands have 8 columns, 5 degrees apart, that
 * are counted from the south: every 5 degrees up to 55, and in every other
 * column also 65 and 75. Some of those go on to 85, in the south or the north.
 */
static struct dubhe_sbas_point *sbas_grid_point(struct dubhe_sbas *sbas,
						unsigned int band,
						unsigned int point)
{
	unsigned int col, num;
	int lat;

	for (col = 8 * band; col < 8 * band + 8 && col < DUBHE_SBAS_COLUMNS;
	     col++) {
		bool south = col % 18 == 8, north = col % 18 == 0;

		num = col % 2 ? 23 : 27 + south + north;
		if (point >= num) {
			point -= num;
			continue;
		}

		if (col % 2) {
			lat = -55 + 5 * point;
		} else {
			lat = -75 + 10 * ((int)point - south);
			if (lat > -55)
				lat = -55 + 5 * ((int)point - south - 2);
			if (lat > 55)
				lat = 65 + 10 * ((int)point - south - 25);
		}

		return &sbas->grid[(lat + 85) / 5][col];
	}

	return NULL;
}

static void sbas_decode_grid(struct dubhe_sbas *sbas, const u8 *bits)
{
	unsigned int band = sbas_field(bits, 14, 4);
	unsigned int first = 15 * sbas_field(bits, 18, 4), i, delay, quality;
	struct dubhe_sbas_point *point;

	if (band >= DUBHE_SBAS_BANDS || sbas_field(bits, 217, 2) != sbas->iodi)
		return;

	for (i = 0; i < 15 && first + i < sbas->band[band].num; i++) {
		point = sbas_grid_point(sbas, band,
					sbas->band[band].point[first + i]);
		if (!point)
			continue;
		delay = sbas_field(bits, 22 + 13 * i, 9);
		quality = sbas_field(bits, 31 + 13 * i, 4);
		/* The highest values mean not to use it, or not known */
		point->valid = delay != 511 && quality != 15;
		point->delay = delay;
		point->time = sbas->seconds;
	}
}

static void sbas_decode(struct dubhe_sbas *sbas, const u8 *bits, s64 now)
{
	unsigned int i, type = sbas_field(bits, 8, 6);

	switch (type) {
	case 0:
		/* A test signal, but often with the content of type 2 */
		if (!sbas_field(bits, 14, 32))
			return;
		type = 2;
		fallthrough;
	case 2 ... 5:
		if (sbas_field(bits, 16, 2) == sbas->iodp)
			sbas_decode_fast(sbas, bits, 13 * (type - 2), 13, 18,
					 now);
		break;
	case 1:
		sbas_decode_mask(sbas, bits);
		break;
	case 6:
		for (i = 0; i < sbas->num_sats; i++)
			sbas->sat[i].quality = sbas_field(bits, 22 + 4 * i, 4);
		break;
	case 18:
		sbas_decode_grid_mask(sbas, bits);
		break;
	case 24:
		if (sbas_field(bits, 110, 2) == sbas->iodp)
			sbas_decode_fast(sbas, bits,
					 13 * sbas_field(bits, 112, 2), 6, 14,
					 now);
		sbas_decode_long(sbas, bits + 120, now);
		break;
	case 25:
		sbas_decode_long(sbas, bits + 14, now);
		sbas_decode_long(sbas, bits + 120, now);
		break;
	case 26:
		sbas_decode_grid(sbas, bits);
		break;
	}
}

static void sbas_set_source(struct dubhe_sbas *sbas, u8 sv)
{
	sbas->source = sv;
	sbas->num_sats = 0;
	memset(sbas->band, 0, sizeof(sbas->band));
	memset(sbas->grid, 0, sizeof(sbas->grid));
}

/* Look for a message in the last few seconds. Returns NULL if there is none. */
static u8 *sbas_find_message(struct dubhe_sbas *sbas,
			     struct dubhe_sbas_channel *ch)
{
	/* How often the signal slips varies, so there is no best cost */
	static const u8 costs[] = { 2, 1, 3 };
	unsigned int phase, i;

	if (ch->locked) {
		const u8 *symbols = ch->symbols + ch->phase +
				    2 * (ch->start - SBAS_MARGIN);

		for (i = 0; i < ARRAY_SIZE(costs); i++) {
			sbas_viterbi(sbas, symbols,
				     SBAS_MSG_BITS + 2 * SBAS_MARGIN, costs[i]);
			if (sbas_check(sbas->bits + SBAS_MARGIN))
				return sbas->bits + SBAS_MARGIN;
		}
		return NULL;
	}

	/* It is not known which symbols belong together, nor where it starts */
	for (phase = 0; phase < 2; phase++) {
		sbas_viterbi(sbas, ch->symbols + phase, DUBHE_SBAS_BITS,
			     costs[0]);
		for (i = SBAS_MARGIN; i < SBAS_MARGIN + SBAS_MSG_BITS; i++) {
			if (!sbas_check(sbas->bits + i))
				continue;
			ch->phase = phase;
			ch->start = i;
			return sbas->bits + i;
		}
	}

	return NULL;
}

static void sbas_add_symbols(struct dubhe_sbas *sbas,
			     struct dubhe_sbas_channel *ch, const u8 *rec,
			     s64 now)
{
	const unsigned int keep = sizeof(ch->symbols) - SBAS_SYMBOLS;
	unsigned int i;
	u8 *bits;

	memmove(ch->symbols, ch->symbols + SBAS_SYMBOLS, keep);
	for (i = 0; i < SBAS_SYMBOLS; i++)
		ch->symbols[keep + i] = get_unaligned_le32(rec + 8 + i / 32 * 4) >>
					(31 - i % 32) & 1;
	ch->num = min(ch->num + SBAS_SYMBOLS, sizeof(ch->symbols));
	if (ch->num < sizeof(ch->symbols))
		return;

	/* Corrections of different satellites must not be mixed */
	if (sbas->source && sbas->source != ch->sv &&
	    now - sbas->source_time < SBAS_SOURCE_AGE)
		return;

	bits = sbas_find_message(sbas, ch);
	if (!bits) {
		if (++ch->misses > SBAS_MAX_MISSES)
			ch->locked = false;
		return;
	}
	ch->misses = 0;

	/* The first one could be chance; the next one is at the same place */
	if (!ch->locked) {
		ch->locked = true;
		return;
	}

	if (sbas->source != ch->sv)
		sbas_set_source(sbas, ch->sv);
	sbas->source_time = now;
	sbas_decode(sbas, bits, now);
}

/**
 * dubhe_sbas_update - handle one second of symbols
 * @sbas: state
 * @msg: message with the symbols of all satellites
 * @len: its length
 * @now: time in ms from a clock that never stops
 */
void dubhe_sbas_update(struct dubhe_sbas *sbas, const u8 *msg,
		       unsigned int len, s64 now)
{
	unsigned int i, k, pos = SBAS_MSG_HDR_LEN;
	struct dubhe_sbas_channel *ch;

	for (i = 0; i < msg[8] && pos + SBAS_MSG_REC_LEN <= len; i++) {
		const u8 *rec = msg + pos;
		u32 msec = get_unaligned_le32(rec + 4);

		pos += SBAS_MSG_REC_LEN;
		if (rec[0] < SBAS_FIRST_SV ||
		    rec[0] >= SBAS_FIRST_SV + DUBHE_SBAS_NUM_SV)
			continue;

		/* Its own channel, or else the one unused for longest */
		ch = &sbas->ch[0];
		for (k = 0; k < DUBHE_SBAS_CHANNELS; k++) {
			if (sbas->ch[k].sv == rec[0]) {
				ch = &sbas->ch[k];
				break;
			}
			if (sbas->ch[k].time < ch->time)
				ch = &sbas->ch[k];
		}
		if (ch->sv != rec[0]) {
			if (dubhe_sbas_active(ch, now))
				continue;
			memset(ch, 0, sizeof(*ch));
			ch->sv = rec[0];
		} else if (msec - ch->msec < 900) {
			continue;
		} else if (msec - ch->msec > 1100) {
			ch->num = 0;
			ch->locked = false;
		}
		ch->msec = msec;
		ch->time = now;
		sbas_add_symbols(sbas, ch, rec, now);
	}
}

/* To be called before the corrections are used or added to */
void dubhe_sbas_set_time(struct dubhe_sbas *sbas, s64 now)
{
	sbas->seconds = div_s64(now, 1000);
	if (sbas->source && now - sbas->source_time > SBAS_DATA_AGE)
		sbas_set_source(sbas, 0);
}

/* The receiver was off, but the corrections are still good for a while */
void dubhe_sbas_restart(struct dubhe_sbas *sbas)
{
	memset(sbas->ch, 0, sizeof(sbas->ch));
}

/* Value times 2^-@shift with a drift of @rate times 2^-@rate_shift per second */
static s32 sbas_scale(s32 val, s32 rate, s32 dt, u32 unit, unsigned int shift,
		      unsigned int rate_shift)
{
	return ((s64)val * unit >> shift) +
	       ((s64)rate * dt * unit >> rate_shift);
}

/**
 * dubhe_sbas_correct - fill in the corrections for a GPS satellite
 * @sbas: state
 * @obs: observation of the satellite
 * @now: as for dubhe_sbas_update()
 *
 * Return: false if the satellite must not be used
 */
bool dubhe_sbas_correct(const struct dubhe_sbas *sbas, struct dubhe_obs *obs,
			s64 now)
{
	const struct dubhe_sbas_sat *sat = sbas->sat;
	unsigned int i;
	s32 dt = 0;

	for (i = 0; i < sbas->num_sats && sat->sv != obs->sv; i++)
		sat++;
	if (i == sbas->num_sats || !sat->have_fast ||
	    now - sat->fast_time > SBAS_FAST_AGE)
		return true;

	/* These two mean not to use it, and that it is not monitored */
	if (sat->quality == 15)
		return false;
	if (sat->quality == 14)
		return true;

	/* The orbit errors are those of one set of orbit data */
	if (!sat->have_long || now - sat->long_time > SBAS_LONG_AGE ||
	    sat->iode != obs->eph->iode)
		return true;

	if (sat->velocity) {
		dt = obs->tx_ms / 1000 % SBAS_DAY - sat->time * 16;
		if (dt > SBAS_DAY / 2)
			dt -= SBAS_DAY;
		else if (dt < -SBAS_DAY / 2)
			dt += SBAS_DAY;
	}

	/* Position in 1/8 m and 2^-11 m/s, clock in 2^-31 s and 2^-39 s/s */
	for (i = 0; i < 3; i++)
		obs->pos_error[i] = sbas_scale(sat->pos[i],
					       sat->velocity ? sat->vel[i] : 0,
					       dt, 1000, 3, 11);
	/* The speed of light is 299792458000 mm/s, or this times 2^10 */
	obs->range_error = sat->fast * 125 +
			   sbas_scale(sat->af0, sat->velocity ? sat->af1 : 0,
				      dt, 292766072, 21, 29);
	obs->corrected = true;

	return true;
}

/**
 * dubhe_sbas_visible - find out which satellites are worth searching for
 * @lat: latitude in units of 1e-7 degrees
 * @lon: longitude
 *
 * Each system only serves its own region.
 *
 * Return: bit mask of satellite numbers, counted from 120
 */
u32 dubhe_sbas_visible(s32 lat, s32 lon)
{
	lat /= 10000000;
	lon /= 10000000;

	if (lon < -40)			/* WAAS */
		return BIT(11) | BIT(13) | BIT(15) | BIT(18);
	if (lon < 45)			/* EGNOS */
		return BIT(1) | BIT(3) | BIT(6) | BIT(16);
	if (lat < -10 && lon > 100)	/* SouthPAN */
		return BIT(2);
	if (lon < 100)			/* GAGAN */
		return BIT(7) | BIT(8) | BIT(12);

	/* MSAS, BDSBAS and KASS */
	return BIT(9) | BIT(10) | BIT(14) | BIT(17);
}
