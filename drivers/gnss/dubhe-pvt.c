// SPDX-License-Identifier: GPL-2.0
/*
 * Marvell Dubhe GNSS receiver: position, velocity and time solution
 *
 * This file is built with floating point enabled. Nothing in it may be called
 * outside a kernel_fpu_begin() section. There is no maths library to use, and
 * conversions between 64-bit integers and floating point must be avoided, as
 * they need compiler support functions which the kernel does not have.
 */

#include "dubhe.h"

#define PI		3.14159265358979323846
/* The value of pi that the orbit parameters are defined with */
#define GPS_PI		3.1415926535898
#define LIGHT_SPEED	299792458.0
#define EARTH_GM	3.986005e14
#define EARTH_RATE	7.2921151467e-5
#define REL_F		(-4.442807633e-10)
#define WGS84_A		6378137.0
#define WGS84_E2	6.69437999014e-3
#define L1_WAVELENGTH	(LIGHT_SPEED / 1575.42e6)

#define P2(n)		(1.0 / (1ULL << (n)))
#define P2_19		P2(19)
#define P2_29		P2(29)
#define P2_31		P2(31)
#define P2_33		P2(33)
#define P2_43		P2(43)
#define P2_55		P2(55)

#define MAX_ITER	10
#define SMOOTH_COUNT	60
#define MIN_ELEVATION	5	/* degrees */
#define MAX_RESIDUAL	60.0	/* metres */
#define MAX_JUMP	150.0	/* metres */

static double m_abs(double x)
{
	return x < 0 ? -x : x;
}

static double m_sqrt(double x)
{
	union { double d; u64 w; } u;
	double r;
	int i;

	if (!(x > 0))
		return 0;

	/* Halving the exponent gives a start within a few percent */
	u.d = x;
	u.w = (u.w >> 1) + (0x1ff8ULL << 48);
	r = u.d;
	for (i = 0; i < 5; i++)
		r = 0.5 * (r + x / r);

	return r;
}

static double m_sin_poly(double x)
{
	double z = x * x;

	return x * (1 + z * (-1.0 / 6 + z * (1.0 / 120 + z * (-1.0 / 5040 +
	       z * (1.0 / 362880 + z * (-1.0 / 39916800 +
	       z * (1.0 / 6227020800.0 + z * (-1.0 / 1307674368000.0))))))));
}

static double m_cos_poly(double x)
{
	double z = x * x;

	return 1 + z * (-0.5 + z * (1.0 / 24 + z * (-1.0 / 720 +
	       z * (1.0 / 40320 + z * (-1.0 / 3628800 +
	       z * (1.0 / 479001600 + z * (-1.0 / 87178291200.0 +
	       z * (1.0 / 20922789888000.0))))))));
}

static void m_sincos(double x, double *s, double *c)
{
	double q = x * (2 / PI), r, ps, pc;
	s32 k = (s32)(q < 0 ? q - 0.5 : q + 0.5);

	r = x - k * 1.57079632673412561417e+00;
	r -= k * 6.07710050650619224932e-11;
	ps = m_sin_poly(r);
	pc = m_cos_poly(r);

	switch (k & 3) {
	case 0:
		*s = ps;
		*c = pc;
		break;
	case 1:
		*s = pc;
		*c = -ps;
		break;
	case 2:
		*s = -ps;
		*c = -pc;
		break;
	default:
		*s = -pc;
		*c = ps;
		break;
	}
}

static double m_sin(double x)
{
	double s, c;

	m_sincos(x, &s, &c);

	return s;
}

static double m_cos(double x)
{
	double s, c;

	m_sincos(x, &s, &c);

	return c;
}

/* For 0 <= x <= 1 */
static double m_atan_unit(double x)
{
	double z, sum = 0;
	int i;

	/* Halve the angle twice, which leaves at most 0.2 */
	x = x / (1 + m_sqrt(1 + x * x));
	x = x / (1 + m_sqrt(1 + x * x));
	z = x * x;
	for (i = 23; i > 0; i -= 2)
		sum = 1.0 / i - z * sum;

	return 4 * x * sum;
}

static double m_atan2(double y, double x)
{
	double ax = m_abs(x), ay = m_abs(y), a;

	if (ax == 0 && ay == 0)
		return 0;

	a = ay <= ax ? m_atan_unit(ay / ax) : PI / 2 - m_atan_unit(ax / ay);
	if (x < 0)
		a = PI - a;

	return y < 0 ? -a : a;
}

static s32 m_round(double x)
{
	return (s32)(x < 0 ? x - 0.5 : x + 0.5);
}

static double m_dot(const double *a, const double *b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static double m_week(double t)
{
	if (t > 302400)
		return t - 604800;
	if (t < -302400)
		return t + 604800;

	return t;
}

/* Position and clock error of a satellite at time @t in seconds of the week */
static void sat_pos(const struct dubhe_eph *e, double t, double *pos,
		    double *clk)
{
	double sqrta = e->sqrta * P2_19, a = sqrta * sqrta;
	double ecc = e->ecc * P2_33;
	double dt, tk, m, ek, se, ce, v, p, s2, c2, u, r, inc, om;
	double su, cu, si, ci, so, co, x, y;
	int i;

	dt = m_week(t - e->toc * 16.0);
	*clk = e->af0 * P2_31 + dt * (e->af1 * P2_43 + dt * e->af2 * P2_55) -
	       e->tgd * P2_31;
	t -= *clk;

	tk = m_week(t - e->toe * 16.0);
	m = e->m0 * P2_31 * GPS_PI +
	    (m_sqrt(EARTH_GM / (a * a * a)) + e->dn * P2_43 * GPS_PI) * tk;
	ek = m;
	for (i = 0; i < 8; i++)
		ek = m + ecc * m_sin(ek);
	m_sincos(ek, &se, &ce);
	*clk += REL_F * ecc * sqrta * se;

	v = m_atan2(m_sqrt(1 - ecc * ecc) * se, ce - ecc);
	p = v + e->w * P2_31 * GPS_PI;
	m_sincos(2 * p, &s2, &c2);
	u = p + (e->cus * s2 + e->cuc * c2) * P2_29;
	r = a * (1 - ecc * ce) + (e->crs * s2 + e->crc * c2) / 32;
	inc = (e->i0 * P2_31 + e->idot * P2_43 * tk) * GPS_PI +
	      (e->cis * s2 + e->cic * c2) * P2_29;
	om = e->om0 * P2_31 * GPS_PI +
	     (e->omd * P2_43 * GPS_PI - EARTH_RATE) * tk -
	     EARTH_RATE * (e->toe * 16.0);

	m_sincos(u, &su, &cu);
	m_sincos(inc, &si, &ci);
	m_sincos(om, &so, &co);
	x = r * cu;
	y = r * su;
	pos[0] = x * co - y * ci * so;
	pos[1] = x * so + y * ci * co;
	pos[2] = y * si;
}

static void ecef_to_geodetic(const double *pos, double *lat, double *lon,
			     double *height)
{
	double p = m_sqrt(pos[0] * pos[0] + pos[1] * pos[1]);
	double s, c, n = WGS84_A, h = 0;
	int i;

	*lon = m_atan2(pos[1], pos[0]);
	*lat = m_atan2(pos[2], p * (1 - WGS84_E2));
	for (i = 0; i < 5; i++) {
		m_sincos(*lat, &s, &c);
		n = WGS84_A / m_sqrt(1 - WGS84_E2 * s * s);
		h = p * c + pos[2] * s - WGS84_A * WGS84_A / n;
		*lat = m_atan2(pos[2], p * (1 - WGS84_E2 * n / (n + h)));
	}
	*height = h;
}

/* Broadcast ionosphere model; angles in radians, result in metres */
static double iono_delay(const struct dubhe_iono *iono, double lat, double lon,
			 double el, double az, double t)
{
	static const double as[] = { P2(30), P2(27), P2(24), P2(24) };
	static const double bs[] = { 2048, 16384, 65536, 65536 };
	double e = el / PI, psi, phi, lam, f, x, amp = 0, per = 0, pw = 1;
	double sa, ca;
	int i;

	f = 0.53 - e;
	f = 1 + 16 * f * f * f;
	if (!iono->valid)
		return 5e-9 * f * LIGHT_SPEED;

	psi = 0.0137 / (e + 0.11) - 0.022;
	m_sincos(az, &sa, &ca);
	phi = lat / PI + psi * ca;
	if (phi > 0.416)
		phi = 0.416;
	else if (phi < -0.416)
		phi = -0.416;
	lam = lon / PI + psi * sa / m_cos(phi * PI);
	phi += 0.064 * m_cos((lam - 1.617) * PI);

	t += 43200 * lam;
	t -= 86400 * (s32)(t / 86400);
	if (t < 0)
		t += 86400;

	for (i = 0; i < 4; i++) {
		amp += iono->alpha[i] * as[i] * pw;
		per += iono->beta[i] * bs[i] * pw;
		pw *= phi;
	}
	if (amp < 0)
		amp = 0;
	if (per < 72000)
		per = 72000;

	x = 2 * PI * (t - 50400) / per;
	if (m_abs(x) < 1.57)
		amp = 5e-9 + amp * (1 - x * x / 2 + x * x * x * x / 24);
	else
		amp = 5e-9;

	return amp * f * LIGHT_SPEED;
}

static double tropo_delay(double sin_el)
{
	return 2.47 / ((sin_el < 0.05 ? 0.05 : sin_el) + 0.0121);
}

/* Invert the normal matrix; the inverse ends up in the right half */
static bool invert(double (*n)[8])
{
	double f, t;
	int i, j, k, p;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 4; j++)
			n[i][4 + j] = i == j;

	for (i = 0; i < 4; i++) {
		p = i;
		for (k = i + 1; k < 4; k++)
			if (m_abs(n[k][i]) > m_abs(n[p][i]))
				p = k;
		if (m_abs(n[p][i]) < 1e-9)
			return false;
		for (j = 0; j < 8; j++) {
			t = n[i][j];
			n[i][j] = n[p][j];
			n[p][j] = t;
		}
		f = 1 / n[i][i];
		for (j = 0; j < 8; j++)
			n[i][j] *= f;
		for (k = 0; k < 4; k++) {
			if (k == i)
				continue;
			f = n[k][i];
			for (j = 0; j < 8; j++)
				n[k][j] -= f * n[i][j];
		}
	}

	return true;
}

/* One weighted least squares step on the residuals; @d gets the correction */
static bool least_squares(struct dubhe_pvt *pvt, unsigned int num, bool weighted,
			  double *d)
{
	double b[4] = {}, w;
	unsigned int s;
	int i, j;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 4; j++)
			pvt->n[i][j] = 0;

	for (s = 0; s < num; s++) {
		if (!pvt->s[s].ok)
			continue;
		w = weighted ? pvt->s[s].weight : 1;
		for (i = 0; i < 4; i++) {
			for (j = 0; j < 4; j++)
				pvt->n[i][j] += w * pvt->s[s].row[i] *
						pvt->s[s].row[j];
			b[i] += w * pvt->s[s].row[i] * pvt->s[s].res;
		}
	}

	if (!invert(pvt->n))
		return false;

	for (i = 0; i < 4; i++) {
		d[i] = 0;
		for (j = 0; j < 4; j++)
			d[i] += pvt->n[i][4 + j] * b[j];
	}

	return true;
}

static double median(double *v, unsigned int num)
{
	unsigned int i, j;
	double t;

	for (i = 1; i < num; i++) {
		t = v[i];
		for (j = i; j > 0 && v[j - 1] > t; j--)
			v[j] = v[j - 1];
		v[j] = t;
	}

	return num ? v[num / 2] : 0;
}

/*
 * Combine the noisy code ranges with the steadier Doppler. Any difference that
 * the receiver clock makes between the two is the same for all satellites, so
 * the median takes care of it.
 */
static void smooth_ranges(struct dubhe_pvt *pvt, const struct dubhe_obs *obs,
			  unsigned int num)
{
	double diff[DUBHE_MAX_OBS], common, dt, e;
	struct dubhe_smooth *sm;
	unsigned int i, n = 0;

	for (i = 0; i < num; i++) {
		sm = &pvt->smooth[obs[i].sv - 1];
		dt = (obs[i].msec - sm->msec) * 1e-3;
		if (!sm->count || dt > 5) {
			sm->count = 0;
			continue;
		}
		sm->range += dt * 0.5 * (pvt->s[i].rate + sm->rate);
		diff[n++] = pvt->s[i].pr - sm->range;
	}
	common = median(diff, n);

	for (i = 0; i < num; i++) {
		sm = &pvt->smooth[obs[i].sv - 1];
		e = pvt->s[i].pr - sm->range - common;
		if (sm->count && m_abs(e) < MAX_JUMP) {
			if (sm->count < SMOOTH_COUNT)
				sm->count++;
			sm->range += common + e / sm->count;
		} else {
			sm->count = 1;
			sm->range = pvt->s[i].pr;
		}
		sm->msec = obs[i].msec;
		sm->rate = pvt->s[i].rate;
		pvt->s[i].pr = sm->range;
	}
}

/*
 * Solve for the position from the satellites marked ok. @x holds the position
 * and the receiver clock error in metres.
 */
static bool solve(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		  unsigned int num, const struct dubhe_iono *iono, double t0,
		  double *x)
{
	double lat = 0, lon = 0, h, d[4], q[3], los[3], g, th, s, c;
	double slat = 0, clat = 1, slon = 0, clon = 1, up, east, north, el, az;
	unsigned int i;
	int iter, k;

	for (iter = 0; iter < MAX_ITER; iter++) {
		bool local = iter > 0 && m_dot(x, x) > 4e13 && m_dot(x, x) < 5e13;

		if (local) {
			ecef_to_geodetic(x, &lat, &lon, &h);
			m_sincos(lat, &slat, &clat);
			m_sincos(lon, &slon, &clon);
		}

		for (i = 0; i < num; i++) {
			const double *p = pvt->s[i].pos;

			/* The Earth turns while the signal is on its way */
			for (k = 0; k < 3; k++)
				los[k] = p[k] - x[k];
			th = EARTH_RATE * m_sqrt(m_dot(los, los)) / LIGHT_SPEED;
			m_sincos(th, &s, &c);
			q[0] = p[0] * c + p[1] * s;
			q[1] = p[1] * c - p[0] * s;
			q[2] = p[2];
			for (k = 0; k < 3; k++)
				los[k] = q[k] - x[k];
			g = m_sqrt(m_dot(los, los));
			for (k = 0; k < 3; k++)
				pvt->s[i].row[k] = -los[k] / g;
			pvt->s[i].row[3] = 1;
			pvt->s[i].res = pvt->s[i].pr - (g + x[3]);

			if (!local)
				continue;

			east = (-slon * los[0] + clon * los[1]) / g;
			north = (-slat * clon * los[0] - slat * slon * los[1] +
				 clat * los[2]) / g;
			up = (clat * clon * los[0] + clat * slon * los[1] +
			      slat * los[2]) / g;
			el = m_atan2(up, m_sqrt(1 - up * up));
			az = m_atan2(east, north);
			if (az < 0)
				az += 2 * PI;
			obs[i].elevation = m_round(el * 180 / PI);
			obs[i].azimuth = m_round(az * 180 / PI) % 360;
			pvt->s[i].res -= tropo_delay(up) +
				iono_delay(iono, lat, lon, el, az, t0);
		}

		if (!least_squares(pvt, num, true, d))
			return false;
		for (k = 0; k < 4; k++)
			x[k] += d[k];
		if (local && m_dot(d, d) < 1e-4)
			return true;
	}

	return false;
}

static u16 dop(double x)
{
	x = m_sqrt(x) * 100;

	return x > 9999 ? 9999 : m_round(x);
}

/* The signal power relative to 20 dB-Hz: ranges from strong signals are better */
static double signal_weight(u8 cn0)
{
	double w = 1;

	if (cn0 > 45)
		cn0 = 45;
	for (; cn0 >= 23; cn0 -= 3)
		w *= 2;

	return w;
}

void dubhe_pvt_solve(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		     unsigned int num, const struct dubhe_iono *iono,
		     struct dubhe_fix *fix)
{
	double x[4], d[4], t, t0, lat, lon, h, worst, later[3], clk, vn, ve, a;
	double s, c, sl, cl, ql[4][4], enu[3];
	unsigned int i, used, drop;
	s32 ref = 0;
	int j, k, m;
	double base = 0;
	bool first = true;

	fix->valid = false;
	fix->num_used = 0;

	for (i = 0; i < num; i++) {
		if (first || obs[i].tx_ms - ref > 0)
			ref = obs[i].tx_ms;
		first = false;
	}
	t0 = ref * 1e-3;
	if (num)
		base = ((s32)(obs[0].msec % DUBHE_MS_PER_WEEK) - ref) * 1e-3;

	for (i = 0, used = 0; i < num; i++) {
		double code = (obs[i].chips + obs[i].frac * P2(30)) / 1.023e6;
		double rate = -L1_WAVELENGTH * 1000 * P2(21) *
			      obs[i].doppler;
		double tau = (ref - obs[i].tx_ms) * 1e-3 - code;

		t = obs[i].tx_ms * 1e-3 + code;
		sat_pos(obs[i].eph, t, pvt->s[i].pos, &pvt->s[i].clk);
		sat_pos(obs[i].eph, t + 0.5, later, &clk);
		for (k = 0; k < 3; k++)
			pvt->s[i].vel[k] = (later[k] - pvt->s[i].pos[k]) * 2;
		pvt->s[i].clk_rate = (clk - pvt->s[i].clk) * 2;
		pvt->s[i].rate = rate;

		/*
		 * Smoothing needs ranges that are measured against a steady
		 * clock, so use the receiver's own here instead of ref
		 */
		pvt->s[i].pr = (tau + base) * LIGHT_SPEED;

		pvt->s[i].weight = signal_weight(obs[i].cn0);
		pvt->s[i].ok = true;
		obs[i].used = false;
		used++;
	}

	smooth_ranges(pvt, obs, num);
	for (i = 0; i < num; i++)
		pvt->s[i].pr += (pvt->s[i].clk - base) * LIGHT_SPEED;

	if (used < 4)
		return;

	for (;;) {
		for (k = 0; k < 3; k++)
			x[k] = pvt->have_pos ? pvt->pos[k] : 0;
		x[3] = -0.075 * LIGHT_SPEED;
		if (!solve(pvt, obs, num, iono, t0, x)) {
			pvt->have_pos = false;
			return;
		}

		/* Leave out low satellites, then the worst one that misfits */
		drop = num;
		worst = 0;
		for (i = 0; i < num; i++) {
			if (!pvt->s[i].ok || used <= 4)
				continue;
			if (obs[i].elevation < MIN_ELEVATION) {
				drop = i;
				break;
			}
			a = m_abs(pvt->s[i].res);
			if (a > MAX_RESIDUAL && a > worst) {
				worst = a;
				drop = i;
			}
		}
		if (drop == num)
			break;
		pvt->s[drop].ok = false;
		used--;
	}

	for (i = 0; i < num; i++)
		if (pvt->s[i].ok && m_abs(pvt->s[i].res) > 2 * MAX_RESIDUAL)
			return;

	ecef_to_geodetic(x, &lat, &lon, &h);
	if (h < -1000 || h > 50000)
		return;

	for (k = 0; k < 3; k++)
		pvt->pos[k] = x[k];
	pvt->have_pos = true;

	/* The geometry alone, turned to east, north and up */
	if (!least_squares(pvt, num, false, d))
		return;
	m_sincos(lat, &s, &c);
	m_sincos(lon, &sl, &cl);
	{
		const double r[3][3] = {
			{ -sl, cl, 0 },
			{ -s * cl, -s * sl, c },
			{ c * cl, c * sl, s },
		};

		for (j = 0; j < 4; j++)
			for (k = 0; k < 4; k++)
				ql[j][k] = pvt->n[j][4 + k];
		for (m = 0; m < 3; m++) {
			enu[m] = 0;
			for (j = 0; j < 3; j++)
				for (k = 0; k < 3; k++)
					enu[m] += r[m][j] * ql[j][k] * r[m][k];
		}
		fix->hdop = dop(enu[0] + enu[1]);
		fix->vdop = dop(enu[2]);
		fix->pdop = dop(enu[0] + enu[1] + enu[2]);

		/* The same geometry gives the velocity from the Doppler */
		for (i = 0; i < num; i++) {
			const double *row = pvt->s[i].row;

			pvt->s[i].res = pvt->s[i].rate +
					pvt->s[i].clk_rate * LIGHT_SPEED +
					m_dot(row, pvt->s[i].vel);
		}
		if (!least_squares(pvt, num, true, d))
			return;
		ve = m_dot(r[0], d);
		vn = m_dot(r[1], d);
	}

	for (i = 0; i < num; i++)
		obs[i].used = pvt->s[i].ok;

	a = m_atan2(ve, vn) * 180 / PI;
	if (a < 0)
		a += 360;
	fix->course = m_round(a * 100) % 36000;
	fix->speed_mm_s = m_round(m_sqrt(ve * ve + vn * vn) * 1000);
	fix->lat = m_round(lat * 180 / PI * 1e7);
	fix->lon = m_round(lon * 180 / PI * 1e7);
	fix->height_mm = m_round(h * 1000);
	fix->tow_ms = ref - m_round(x[3] / LIGHT_SPEED * 1000);
	fix->num_used = used;
	fix->valid = true;
}
