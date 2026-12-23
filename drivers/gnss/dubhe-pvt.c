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

/* GLONASS uses slightly different constants, and a frequency per satellite */
#define GLO_EARTH_GM	3.986004418e14
#define GLO_EARTH_RATE	7.292115e-5
#define GLO_EARTH_A	6378136.0
#define GLO_J2		1.08262575e-3
#define GLO_FREQ(k)	(1602e6 + (k) * 562.5e3)
#define GLO_IONO_SCALE	0.966
#define GLO_STEP	60.0	/* seconds */
/* Delay of GLONASS in this receiver, as measured, and how sure that is */
#define GLO_DELAY	-157.0	/* metres */
#define GLO_DELAY_DEV	20.0

#define P2(n)		(1.0 / (1ULL << (n)))
#define P2_19		P2(19)
#define P2_29		P2(29)
#define P2_31		P2(31)
#define P2_33		P2(33)
#define P2_43		P2(43)
#define P2_55		P2(55)

/* Of the Earth, to that of the ionosphere at a height of 350 km */
#define IONO_RADIUS_RATIO	(6378136.3 / (6378136.3 + 350e3))
#define SBAS_GRID_AGE	600	/* seconds */

#define MAX_ITER	10
#define MIN_ELEVATION	5	/* degrees */
#define MAX_RESIDUAL	60.0	/* metres */

/* Tracking filter tuning, in metres and seconds */
#define MAX_GAP		10.0
#define CLOCK_JUMP	300.0
#define ACCEL_VAR	4.0
#define CLOCK_VAR	100.0
#define DRIFT_VAR	10.0
#define DELAY_VAR	1e-4
#define RATE_DEV	0.1
#define START_RATE_DEV	1.0
#define RANGE_DEV	30.0
#define OUTLIER_DEV	3.0
#define MAX_POS_DEV	100.0
#define MAX_MISFITS	10

/* How far off a prediction can be */
#define PREDICT_TIME_DEV	0.05	/* seconds */
#define PREDICT_ROUGH_DEV	2.0	/* from the real-time clock */
#define PREDICT_CLOCK_RATE	5e-5	/* how far that can drift */
#define PREDICT_RATE_DEV	50.0	/* m/s */
#define PREDICT_WARM_TIME	600	/* seconds until the oscillator cools */
#define PREDICT_POS_DEV		1000.0	/* metres */
#define PREDICT_SPEED		30.0	/* m/s while the receiver was off */

enum { X_POS, X_VEL = 3, X_CLOCK = 6, X_DRIFT, X_DELAY };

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

static int m_floor(double x)
{
	int i = (int)x;

	return i > x ? i - 1 : i;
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

/* Equations of motion in the rotating frame: @y is position and velocity */
static void glo_motion(const double *y, const double *acc, double *dy)
{
	double r2 = m_dot(y, y), r = m_sqrt(r2);
	double k = -GLO_EARTH_GM / (r2 * r);
	double j = 1.5 * GLO_J2 * -k * GLO_EARTH_A * GLO_EARTH_A / r2;
	double q = 5 * y[2] * y[2] / r2;
	double w = GLO_EARTH_RATE;

	dy[0] = y[3];
	dy[1] = y[4];
	dy[2] = y[5];
	dy[3] = (k - j * (1 - q) + w * w) * y[0] + 2 * w * y[4] + acc[0];
	dy[4] = (k - j * (1 - q) + w * w) * y[1] - 2 * w * y[3] + acc[1];
	dy[5] = (k - j * (3 - q)) * y[2] + acc[2];
}

/* Integrate the orbit to @t, in seconds of the Moscow day */
static void glo_sat_pos(const struct dubhe_glo_eph *e, double t, double *pos,
			double *vel, double *clk, double *clk_rate)
{
	double y[6], z[6], sum[6], dy[6], acc[3], left, h;
	static const double at[4] = { 0, 0.5, 0.5, 1 };
	static const double weight[4] = { 1, 2, 2, 1 };
	int i, k;

	left = t - e->tb;
	if (left > 43200)
		left -= 86400;
	else if (left < -43200)
		left += 86400;

	*clk_rate = e->gamma * P2(40);
	*clk = -e->tau * P2(30) + *clk_rate * left;
	left -= *clk;

	for (i = 0; i < 3; i++) {
		y[i] = e->pos[i] * (1000 * P2(11));
		y[3 + i] = e->vel[i] * (1000 * P2(20));
		acc[i] = e->acc[i] * (1000 * P2(30));
	}

	while (left != 0) {
		h = left > GLO_STEP ? GLO_STEP :
		    left < -GLO_STEP ? -GLO_STEP : left;
		left -= h;
		for (i = 0; i < 6; i++) {
			sum[i] = 0;
			dy[i] = 0;
		}
		for (k = 0; k < 4; k++) {
			for (i = 0; i < 6; i++)
				z[i] = y[i] + h * at[k] * dy[i];
			glo_motion(z, acc, dy);
			for (i = 0; i < 6; i++)
				sum[i] += weight[k] * dy[i];
		}
		for (i = 0; i < 6; i++)
			y[i] += h / 6 * sum[i];
	}

	for (i = 0; i < 3; i++) {
		pos[i] = y[i];
		vel[i] = y[3 + i];
	}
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

/* Vertical delay at a grid point. Returns false if it is not known. */
static bool sbas_point(const struct dubhe_sbas *sbas, int lat, int lon,
		       double *delay)
{
	const struct dubhe_sbas_point *point;

	if (lat < -85 || lat > 85)
		return false;
	point = &sbas->grid[(lat + 85) / 5]
			   [((lon + 180) / 5 + DUBHE_SBAS_COLUMNS) %
			    DUBHE_SBAS_COLUMNS];
	if (!point->valid || (u16)(sbas->seconds - point->time) > SBAS_GRID_AGE)
		return false;
	*delay = point->delay / 8.0;

	return true;
}

/*
 * Delay from the map of the ionosphere that SBAS satellites send, at the point
 * where the signal passes through it. Returns -1 if that is not on the map.
 */
static double sbas_delay(const struct dubhe_sbas *sbas, double lat, double lon,
			 double el, double az)
{
	double se, ce, sa, ca, s, c, sp, cp, q, psi, v[4], w[4], x, y, sum;
	int la, lo, step, i, num, missing;

	if (!sbas->source || el < 0.02)
		return -1;

	m_sincos(el, &se, &ce);
	m_sincos(az, &sa, &ca);
	m_sincos(lat, &s, &c);
	q = IONO_RADIUS_RATIO * ce;
	psi = PI / 2 - el - m_atan2(q, m_sqrt(1 - q * q));
	m_sincos(psi, &sp, &cp);
	s = s * cp + c * sp * ca;
	c = m_sqrt(1 - s * s);
	x = sp * sa / c;
	lat = m_atan2(s, c) * 180 / PI;
	lon = (lon + m_atan2(x, m_sqrt(1 - x * x))) * 180 / PI;

	/* Squares of 5 degrees, or 10 if there are not enough points */
	for (step = 5; step <= 10; step += 5) {
		/* The rows of the larger ones are at 5, 15, 25, ... */
		la = m_floor((lat - (step - 5)) / step) * step + step - 5;
		lo = m_floor(lon / step) * step;
		x = (lon - lo) / step;
		y = (lat - la) / step;
		w[0] = (1 - x) * (1 - y);
		w[1] = x * (1 - y);
		w[2] = x * y;
		w[3] = (1 - x) * y;

		num = 0;
		missing = 0;
		for (i = 0; i < 4; i++) {
			if (sbas_point(sbas, la + (i > 1 ? step : 0),
				       lo + (i == 1 || i == 2 ? step : 0),
				       &v[i]))
				num++;
			else
				missing = i;
		}
		if (num < 3)
			continue;
		if (num == 3) {
			/* A plane through the others, but only between them */
			i = (missing + 2) % 4;
			if (missing == 0 || missing == 3)
				x = 1 - x;
			if (missing < 2)
				y = 1 - y;
			if (x + y > 1)
				continue;
			w[missing] = 0;
			v[missing] = 0;
			w[i] = 1 - x - y;
			w[i ^ 1] = x;
			w[3 - i] = y;
		}

		for (sum = 0, i = 0; i < 4; i++)
			sum += w[i] * v[i];

		return sum / m_sqrt(1 - q * q);
	}

	return -1;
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

/*
 * Work out the distance, direction and signal delays of all satellites, as seen
 * from @x. The delays are left out if that is not yet close to the ground.
 */
static void look(struct dubhe_pvt *pvt, struct dubhe_obs *obs, unsigned int num,
		 const struct dubhe_iono *iono, double t0, const double *x)
{
	double lat, lon, h, q[3], los[3], g, th, s, c, r2 = m_dot(x, x);
	double slat, clat, slon, clon, up, east, north, el, az, delay;
	bool local = r2 > 4e13 && r2 < 5e13;
	unsigned int i;
	int k;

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
		pvt->s[i].range = g;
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
		pvt->s[i].up = up;

		delay = sbas_delay(pvt->sbas, lat, lon, el, az);
		if (delay < 0)
			delay = iono_delay(iono, lat, lon, el, az, t0);
		if (obs[i].glo)
			delay *= GLO_IONO_SCALE;
		pvt->s[i].range += delay + tropo_delay(up);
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
	double d[4];
	unsigned int i;
	int iter, k;

	for (iter = 0; iter < MAX_ITER; iter++) {
		look(pvt, obs, num, iono, t0, x);
		for (i = 0; i < num; i++)
			pvt->s[i].res = pvt->s[i].pr - pvt->s[i].range - x[3] -
					(obs[i].glo ? GLO_DELAY : 0);

		if (!least_squares(pvt, num, true, d))
			return false;
		for (k = 0; k < 4; k++)
			x[k] += d[k];
		if (iter > 1 && m_dot(d, d) < 1e-4)
			return true;
	}

	return false;
}

static u16 dop(double x)
{
	x = m_sqrt(x) * 100;

	return x > 9999 ? 9999 : m_round(x);
}

/* Find a position without knowing anything, and start tracking from it */
static bool acquire(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		    unsigned int num, const struct dubhe_iono *iono, double t0)
{
	static const u8 pos[4] = { X_POS, X_POS + 1, X_POS + 2, X_CLOCK };
	static const u8 rate[4] = { X_VEL, X_VEL + 1, X_VEL + 2, X_DRIFT };
	double x[4] = {}, d[4], worst, a, lat, lon, h;
	unsigned int i, used = num, drop;
	int k, j;

	for (i = 0; i < num; i++)
		pvt->s[i].ok = true;

	for (;;) {
		if (used < 4 || !solve(pvt, obs, num, iono, t0, x))
			return false;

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
			return false;

	ecef_to_geodetic(x, &lat, &lon, &h);
	if (h < -1000 || h > 50000)
		return false;

	/* The same geometry gives the velocity from the Doppler */
	for (i = 0; i < num; i++)
		pvt->s[i].res = pvt->s[i].rate;
	if (!least_squares(pvt, num, true, d))
		return false;

	for (k = 0; k < DUBHE_NUM_STATES; k++)
		for (j = 0; j < DUBHE_NUM_STATES; j++)
			pvt->p[k][j] = 0;
	for (k = 0; k < 3; k++) {
		pvt->x[X_POS + k] = x[k];
		pvt->x[X_VEL + k] = d[k];
	}
	pvt->x[X_CLOCK] = x[3];
	pvt->x[X_DRIFT] = d[3];
	pvt->x[X_DELAY] = GLO_DELAY;
	/* How good this is depends on where the satellites are */
	for (k = 0; k < 4; k++) {
		for (j = 0; j < 4; j++) {
			a = pvt->n[k][4 + j];
			pvt->p[pos[k]][pos[j]] = a * RANGE_DEV * RANGE_DEV;
			pvt->p[rate[k]][rate[j]] = a * START_RATE_DEV *
						   START_RATE_DEV;
		}
	}
	pvt->p[X_DELAY][X_DELAY] = GLO_DELAY_DEV * GLO_DELAY_DEV;
	pvt->misfits = 0;

	return true;
}

/* Move the state and its covariance forward by @dt seconds */
static void predict(struct dubhe_pvt *pvt, double dt)
{
	static const u8 from[4] = { X_VEL, X_VEL + 1, X_VEL + 2, X_DRIFT };
	static const u8 to[4] = { X_POS, X_POS + 1, X_POS + 2, X_CLOCK };
	double (*p)[DUBHE_NUM_STATES] = pvt->p;
	double q;
	int i, k;

	for (i = 0; i < 4; i++)
		pvt->x[to[i]] += dt * pvt->x[from[i]];
	for (i = 0; i < 4; i++)
		for (k = 0; k < DUBHE_NUM_STATES; k++)
			p[to[i]][k] += dt * p[from[i]][k];
	for (i = 0; i < 4; i++)
		for (k = 0; k < DUBHE_NUM_STATES; k++)
			p[k][to[i]] += dt * p[k][from[i]];

	for (i = 0; i < 4; i++) {
		q = (i < 3 ? ACCEL_VAR : DRIFT_VAR) * dt;
		p[to[i]][to[i]] += q * dt * dt / 3;
		p[to[i]][from[i]] += q * dt / 2;
		p[from[i]][to[i]] += q * dt / 2;
		p[from[i]][from[i]] += q;
	}
	p[X_CLOCK][X_CLOCK] += CLOCK_VAR * dt;
	p[X_DELAY][X_DELAY] += DELAY_VAR * dt;
}

/*
 * Correct the state with one measurement, which depends on it through @h and is
 * off by @res. Large errors are not trusted as much. Returns their ratio to
 * what is to be expected.
 */
static double correct(struct dubhe_pvt *pvt, const double *h, double res,
		      double var)
{
	double ph[DUBHE_NUM_STATES], s = 0, ratio, k;
	int i, j;

	for (i = 0; i < DUBHE_NUM_STATES; i++) {
		ph[i] = 0;
		for (j = 0; j < DUBHE_NUM_STATES; j++)
			ph[i] += pvt->p[i][j] * h[j];
	}
	for (i = 0; i < DUBHE_NUM_STATES; i++)
		s += h[i] * ph[i];

	ratio = m_abs(res) / m_sqrt(s + var);
	if (ratio > OUTLIER_DEV)
		var *= (ratio / OUTLIER_DEV) * (ratio / OUTLIER_DEV);
	s += var;

	for (i = 0; i < DUBHE_NUM_STATES; i++) {
		k = ph[i] / s;
		pvt->x[i] += k * res;
		for (j = 0; j < DUBHE_NUM_STATES; j++)
			pvt->p[i][j] -= k * ph[j];
	}

	return ratio;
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

/* Correct the state with all satellites. Returns false if it does not fit. */
static bool track(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		  unsigned int num, const struct dubhe_iono *iono, double t0)
{
	double h[DUBHE_NUM_STATES], x0[3], dev[DUBHE_MAX_OBS], res, jump;
	unsigned int i, used = 0, bad = 0;
	int k;

	look(pvt, obs, num, iono, t0, pvt->x);
	for (k = 0; k < 3; k++)
		x0[k] = pvt->x[k];

	for (i = 0; i < num; i++) {
		pvt->s[i].res = pvt->s[i].pr - pvt->s[i].range -
				(obs[i].glo ? pvt->x[X_DELAY] : 0);
		dev[i] = pvt->s[i].res - pvt->x[X_CLOCK];
		pvt->s[i].ok = obs[i].elevation >= MIN_ELEVATION;
	}

	/* The receiver sets its clock now and then, and it wraps */
	jump = median(dev, num);
	if (m_abs(jump) > CLOCK_JUMP)
		pvt->x[X_CLOCK] += jump;

	for (i = 0; i < num; i++) {
		if (!pvt->s[i].ok)
			continue;
		for (k = 0; k < DUBHE_NUM_STATES; k++)
			h[k] = 0;
		for (k = 0; k < 3; k++)
			h[X_VEL + k] = pvt->s[i].row[k];
		h[X_DRIFT] = 1;
		res = pvt->s[i].rate - m_dot(h + X_VEL, pvt->x + X_VEL) -
		      pvt->x[X_DRIFT];
		correct(pvt, h, res, RATE_DEV * RATE_DEV * pvt->s[i].var);
	}

	for (i = 0; i < num; i++) {
		if (!pvt->s[i].ok)
			continue;
		for (k = 0; k < DUBHE_NUM_STATES; k++)
			h[k] = 0;
		for (k = 0; k < 3; k++)
			h[X_POS + k] = pvt->s[i].row[k];
		h[X_CLOCK] = 1;
		h[X_DELAY] = obs[i].glo ? 1 : 0;
		res = pvt->s[i].pr - pvt->s[i].range - pvt->x[X_CLOCK] -
		      h[X_DELAY] * pvt->x[X_DELAY];
		for (k = 0; k < 3; k++)
			res -= h[k] * (pvt->x[k] - x0[k]);
		used++;
		if (correct(pvt, h, res, RANGE_DEV * RANGE_DEV *
			    pvt->s[i].var) > 2 * OUTLIER_DEV) {
			pvt->s[i].ok = false;
			bad++;
		}
	}

	/* One bad satellite is normal, but most of them cannot all be wrong */
	if (used >= 4 && 2 * bad > used)
		pvt->misfits++;
	else
		pvt->misfits = 0;

	return pvt->misfits < MAX_MISFITS;
}

/* Errors grow for weak signals and low satellites; this is 1 for good ones */
static double variance(u8 cn0, double up)
{
	double v = 1;

	if (cn0 < 15)
		cn0 = 15;
	for (; cn0 < 35; cn0 += 3)
		v *= 1.6;
	if (up < 0.1)
		up = 0.1;

	return v * (0.5 + 0.25 / (up * up));
}

/*
 * It takes a satellite up to 12 s to send the time, but if the time and position
 * are roughly known, only one of the 20 ms bits can be the right one. That is
 * so while tracking, and after a restart as soon as one satellite has the time.
 * Drops the observations that this does not work for, and returns how many are
 * left.
 */
unsigned int dubhe_pvt_resolve(const struct dubhe_pvt *pvt, bool pos_ok,
			       struct dubhe_obs *obs, unsigned int num)
{
	double pos[3], clk, t, code, travel, rx = 0, bits;
	unsigned int i, j, k, n = 0;
	bool have_time = false;

	for (j = 0; pos_ok && pvt->have_ref && j < 2; j++) {
		/* First find the time of reception, then use it */
		for (i = 0; i < num; i++) {
			if (obs[i].partial != !!j || (j && !have_time) ||
			    (!j && have_time))
				continue;
			code = obs[i].tx_ms * 1e-3 +
			       (obs[i].chips + obs[i].frac * P2(30)) / 1.023e6;
			t = j ? rx - 0.075 : code;
			sat_pos(obs[i].eph, t, pos, &clk);
			for (k = 0; k < 3; k++)
				pos[k] -= pvt->ref_pos[k];
			travel = m_sqrt(m_dot(pos, pos)) / LIGHT_SPEED - clk;
			if (!j) {
				rx = code + travel;
				have_time = true;
				continue;
			}
			bits = (rx - travel - code) * 50;
			k = bits < 0 ? 0 : (u32)(bits + 0.5);
			if (m_abs(bits - k) > 0.25)
				continue;
			obs[i].tx_ms += k * 20;
			obs[i].partial = false;
		}
	}

	for (i = 0; i < num; i++)
		if (!obs[i].partial)
			obs[n++] = obs[i];

	return n;
}

void dubhe_pvt_solve(struct dubhe_pvt *pvt, struct dubhe_obs *obs,
		     unsigned int num, const struct dubhe_iono *iono,
		     const struct dubhe_sbas *sbas, struct dubhe_fix *fix)
{
	double d[4], t, t0, lat, lon, h, vn, ve, a, dt, enu[3], s, c, sl, cl;
	const double *x = pvt->x, *v = pvt->x + X_VEL;
	unsigned int i, used = 0;
	s32 msec;
	int j, k, m;

	fix->valid = false;
	fix->num_used = 0;
	fix->corrected = false;
	pvt->sbas = sbas;
	if (!num)
		return;

	msec = obs[0].msec % DUBHE_MS_PER_WEEK;
	t0 = obs[0].tx_ms * 1e-3;

	for (i = 0; i < num; i++) {
		double code = obs[i].chips + obs[i].frac * P2(30);
		double wavelength = L1_WAVELENGTH, vel[3], pos[3], clk;

		obs[i].used = false;
		if (obs[i].glo) {
			code /= 511e3;
			wavelength = LIGHT_SPEED / GLO_FREQ(obs[i].freq);
			glo_sat_pos(obs[i].glo, obs[i].glo_ms * 1e-3 + code,
				    pvt->s[i].pos, vel, &pvt->s[i].clk,
				    &pvt->s[i].clk_rate);
		} else {
			code /= 1.023e6;
			t = obs[i].tx_ms * 1e-3 + code;
			sat_pos(obs[i].eph, t, pvt->s[i].pos, &pvt->s[i].clk);
			/* Later by more, the velocity would not be that at @t */
			sat_pos(obs[i].eph, t + P2(10), pos, &clk);
			for (k = 0; k < 3; k++)
				vel[k] = (pos[k] - pvt->s[i].pos[k]) * 1024;
			pvt->s[i].clk_rate = (clk - pvt->s[i].clk) * 1024;
		}

		/* The range includes the error of the receiver's own clock */
		pvt->s[i].pr = ((msec - obs[i].tx_ms) * 1e-3 - code +
				pvt->s[i].clk) * LIGHT_SPEED;
		pvt->s[i].rate = -wavelength * 1000 * P2(21) * obs[i].doppler +
				 pvt->s[i].clk_rate * LIGHT_SPEED;
		for (k = 0; k < 3; k++)
			pvt->s[i].vel[k] = vel[k];

		if (obs[i].corrected) {
			for (k = 0; k < 3; k++)
				pvt->s[i].pos[k] += obs[i].pos_error[k] * 1e-3;
			pvt->s[i].pr += obs[i].range_error * 1e-3;
		}
	}

	dt = (obs[0].msec - pvt->msec) * 1e-3;
	pvt->msec = obs[0].msec;
	if (dt > MAX_GAP)
		pvt->tracking = false;
	if (pvt->tracking)
		predict(pvt, dt);

	/* The motion of the satellites is known: leave only that of the user */
	look(pvt, obs, num, iono, t0, pvt->x);
	for (i = 0; i < num; i++) {
		pvt->s[i].var = variance(obs[i].cn0,
					 pvt->tracking ? pvt->s[i].up : 1);
		pvt->s[i].weight = 1 / pvt->s[i].var;
	}

	if (!pvt->tracking) {
		double start[4] = {};

		if (num < 4)
			return;
		for (i = 0; i < num; i++)
			pvt->s[i].ok = true;
		if (!solve(pvt, obs, num, iono, t0, start))
			return;
	}
	for (i = 0; i < num; i++) {
		/* Turned with the Earth, like the position in look() */
		a = EARTH_RATE * pvt->s[i].range / LIGHT_SPEED;
		d[0] = pvt->s[i].vel[0] + a * pvt->s[i].vel[1];
		d[1] = pvt->s[i].vel[1] - a * pvt->s[i].vel[0];
		d[2] = pvt->s[i].vel[2];
		pvt->s[i].rate += m_dot(pvt->s[i].row, d);
	}

	if (!pvt->tracking) {
		if (!acquire(pvt, obs, num, iono, t0))
			return;
		pvt->tracking = true;
	}
	if (!track(pvt, obs, num, iono, t0)) {
		pvt->tracking = false;
		return;
	}

	for (i = 0; i < num; i++)
		if (pvt->s[i].ok)
			used++;
	ecef_to_geodetic(x, &lat, &lon, &h);
	if (h < -1000 || h > 50000) {
		pvt->tracking = false;
		return;
	}
	if (used < 3 || pvt->p[0][0] + pvt->p[1][1] + pvt->p[2][2] >
			MAX_POS_DEV * MAX_POS_DEV)
		return;

	/* The geometry alone, turned to east, north and up */
	m_sincos(lat, &s, &c);
	m_sincos(lon, &sl, &cl);
	{
		const double r[3][3] = {
			{ -sl, cl, 0 },
			{ -s * cl, -s * sl, c },
			{ c * cl, c * sl, s },
		};
		bool ok = least_squares(pvt, num, false, d);

		for (m = 0; m < 3; m++) {
			enu[m] = ok ? 0 : 1e4;
			for (j = 0; ok && j < 3; j++)
				for (k = 0; k < 3; k++)
					enu[m] += r[m][j] * pvt->n[j][4 + k] *
						  r[m][k];
		}
		ve = m_dot(r[0], v);
		vn = m_dot(r[1], v);
	}
	fix->hdop = dop(enu[0] + enu[1]);
	fix->vdop = dop(enu[2]);
	fix->pdop = dop(enu[0] + enu[1] + enu[2]);

	for (i = 0; i < num; i++) {
		obs[i].used = pvt->s[i].ok;
		if (obs[i].used && obs[i].corrected)
			fix->corrected = true;
	}

	a = m_atan2(ve, vn) * 180 / PI;
	if (a < 0)
		a += 360;
	fix->course = m_round(a * 100) % 36000;
	fix->speed_mm_s = m_round(m_sqrt(ve * ve + vn * vn) * 1000);
	fix->lat = m_round(lat * 180 / PI * 1e7);
	fix->lon = m_round(lon * 180 / PI * 1e7);
	fix->height_mm = m_round(h * 1000);
	fix->tow_ms = msec - m_round(x[X_CLOCK] / LIGHT_SPEED * 1000);
	fix->num_used = used;
	fix->valid = true;

	for (k = 0; k < 3; k++)
		pvt->ref_pos[k] = x[k];
	pvt->ref_drift = x[X_DRIFT];
	pvt->have_ref = true;
}

/* Distance to a satellite, and its clock error, at the time of reception */
static double predict_range(const struct dubhe_eph *eph, const double *x,
			    double t, double *travel, double *up)
{
	double pos[3], los[3], clk = 0, range = 0, s, c;
	int i, k;

	*travel = 0.075;
	for (i = 0; i < 3; i++) {
		sat_pos(eph, t - *travel, pos, &clk);
		m_sincos(EARTH_RATE * *travel, &s, &c);
		los[0] = pos[0] * c + pos[1] * s - x[0];
		los[1] = pos[1] * c - pos[0] * s - x[1];
		los[2] = pos[2] - x[2];
		range = m_sqrt(m_dot(los, los));
		*travel = range / LIGHT_SPEED;
	}
	for (*up = 0, k = 0; k < 3; k++)
		*up += los[k] * x[k];
	*up /= range * m_sqrt(m_dot(x, x));

	return range - clk * LIGHT_SPEED;
}

static u32 float_bits(double x)
{
	union { float f; u32 w; } u = { .f = x };

	return u.w;
}

static u64 double_bits(double x)
{
	union { double d; u64 w; } u = { .d = x };

	return u.w;
}

/*
 * Predict what the receiver will see of a satellite at @tow_ms, from the
 * position and clock drift of @age seconds ago. The user may have travelled far,
 * so allow for more and more error if that did not help, and then start over.
 * Returns false if the satellite is not in view.
 */
bool dubhe_pvt_predict(const struct dubhe_pvt *pvt, const struct dubhe_eph *eph,
		       s32 tow_ms, u32 age, bool rough, unsigned int attempt,
		       struct dubhe_prediction *out)
{
	double t = tow_ms * 1e-3, r[3], up = 0, rate, dev, time_dev, rate_dev;
	double travel;
	int i;

	if (!pvt->have_ref)
		return false;

	for (i = 0; i < 3; i++)
		r[i] = predict_range(eph, pvt->ref_pos, t + i - 1, &travel, &up);
	if (up < 0.05)
		return false;

	rate = (r[2] - r[0]) / 2 + pvt->ref_drift;
	dev = PREDICT_POS_DEV + PREDICT_SPEED * age;
	out->range_dev = (u32)dev;
	time_dev = PREDICT_TIME_DEV;
	if (rough)
		time_dev = PREDICT_ROUGH_DEV + PREDICT_CLOCK_RATE * age;
	out->time_dev = float_bits(time_dev);
	out->code_dev = float_bits(time_dev + dev / LIGHT_SPEED);
	out->doppler = float_bits(-rate / L1_WAVELENGTH);
	out->doppler_rate = float_bits((2 * r[1] - r[0] - r[2]) /
				       L1_WAVELENGTH);
	rate_dev = PREDICT_RATE_DEV * (1 << attempt % 5);
	if (age > PREDICT_WARM_TIME)
		rate_dev *= 2;
	out->rate_dev = float_bits(rate_dev);
	out->rx_time = double_bits(t);
	out->tx_time = double_bits(t - r[1] / LIGHT_SPEED);

	return true;
}

/* Take over position and clock drift from before a reboot, if they make sense */
bool dubhe_pvt_restore(struct dubhe_pvt *pvt, const u64 *pos, u64 drift)
{
	union { u64 w; double d; } u;
	double r2;
	int i;

	for (i = 0; i < 3; i++) {
		u.w = pos[i];
		pvt->ref_pos[i] = u.d;
	}
	u.w = drift;
	pvt->ref_drift = u.d;

	r2 = m_dot(pvt->ref_pos, pvt->ref_pos);
	pvt->have_ref = r2 > 6.3e6 * 6.3e6 && r2 < 6.5e6 * 6.5e6 &&
			m_abs(pvt->ref_drift) < 1e4;

	return pvt->have_ref;
}
