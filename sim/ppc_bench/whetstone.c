/*
 * Bare-metal Double-Precision Whetstone (whetstone-double) kernel for PowerPC 604.
 * Mirrors UnixBench 6.0.1 whets.c (all 8 modules with exact N1..N8 weights)
 * using freestanding IEEE-754 double-precision math routines.
 */

#include "bench_common.h"

#define NOINLINE __attribute__((noinline))

typedef union {
	double d;
	uint32_t w[2]; /* Big-endian PPC: w[0]=hi, w[1]=lo */
} dbl_bits_t;

static NOINLINE double bench_fabs(double x) {
	return (x < 0.0) ? -x : x;
}

static NOINLINE double bench_sqrt(double x) {
	if (x <= 0.0) return 0.0;
	dbl_bits_t u, g;
	u.d = x;
	int32_t e = (int32_t)((u.w[0] >> 20) & 0x7FFu) - 1023;
	int32_t eh = (e >= 0) ? (e >> 1) : ((e - 1) >> 1);
	g.w[0] = ((uint32_t)(eh + 1023) << 20) | 0x00080000u;
	g.w[1] = 0u;
	double y = g.d;
	y = 0.5 * (y + x / y);
	y = 0.5 * (y + x / y);
	y = 0.5 * (y + x / y);
	y = 0.5 * (y + x / y);
	y = 0.5 * (y + x / y);
	return y;
}

static NOINLINE double poly_sin(double r) {
	double r2 = r * r;
	double p = -1.6059043836821614599e-10;
	p = p * r2 +  2.5052108385441718775e-8;
	p = p * r2 -  2.7557319223985890653e-6;
	p = p * r2 +  1.9841269841269841270e-4;
	p = p * r2 -  8.3333333333333333333e-3;
	p = p * r2 +  1.6666666666666666667e-1;
	return r - r * r2 * p;
}

static NOINLINE double poly_cos(double r) {
	double r2 = r * r;
	double p =  2.0876756987868098979e-9;
	p = p * r2 -  2.7557319223985890653e-7;
	p = p * r2 +  2.4801587301587301587e-5;
	p = p * r2 -  1.3888888888888888889e-3;
	p = p * r2 +  4.1666666666666666667e-2;
	p = p * r2 -  5.0000000000000000000e-1;
	return 1.0 + r2 * p;
}

static NOINLINE double bench_sin(double x) {
	const double inv_pi2 = 0.63661977236758134308;
	const double pi2_hi  = 1.57079632673412561417;
	const double pi2_lo  = 6.07710050650619224932e-11;
	int32_t k = (int32_t)(x * inv_pi2 + ((x >= 0.0) ? 0.5 : -0.5));
	double fk = (double)k;
	double r = (x - fk * pi2_hi) - fk * pi2_lo;
	int32_t q = k & 3;
	if (q == 0) return  poly_sin(r);
	if (q == 1) return  poly_cos(r);
	if (q == 2) return -poly_sin(r);
	return -poly_cos(r);
}

static NOINLINE double bench_cos(double x) {
	const double inv_pi2 = 0.63661977236758134308;
	const double pi2_hi  = 1.57079632673412561417;
	const double pi2_lo  = 6.07710050650619224932e-11;
	int32_t k = (int32_t)(x * inv_pi2 + ((x >= 0.0) ? 0.5 : -0.5));
	double fk = (double)k;
	double r = (x - fk * pi2_hi) - fk * pi2_lo;
	int32_t q = k & 3;
	if (q == 0) return  poly_cos(r);
	if (q == 1) return -poly_sin(r);
	if (q == 2) return -poly_cos(r);
	return  poly_sin(r);
}

static NOINLINE double bench_atan(double x) {
	const double pi_2   = 1.57079632679489661923;
	const double pi_6   = 0.52359877559829887308;
	const double sqrt3  = 1.73205080756887729353;
	const double tan15  = 0.26794919243112270647;
	int neg = 0, recip = 0, shift = 0;

	if (x < 0.0) {
		x = -x;
		neg = 1;
	}
	if (x > 1.0) {
		x = 1.0 / x;
		recip = 1;
	}
	if (x > tan15) {
		x = (x * sqrt3 - 1.0) / (x + sqrt3);
		shift = 1;
	}

	double x2 = x * x;
	double p =  1.0 / 21.0;
	p = -p * x2 + 1.0 / 19.0;
	p = -p * x2 + 1.0 / 17.0;
	p = -p * x2 + 1.0 / 15.0;
	p = -p * x2 + 1.0 / 13.0;
	p = -p * x2 + 1.0 / 11.0;
	p = -p * x2 + 1.0 / 9.0;
	p = -p * x2 + 1.0 / 7.0;
	p = -p * x2 + 1.0 / 5.0;
	p = -p * x2 + 1.0 / 3.0;
	double r = x - x * x2 * p;

	if (shift) r += pi_6;
	if (recip) r = pi_2 - r;
	return neg ? -r : r;
}

static NOINLINE double bench_exp(double x) {
	const double log2e  = 1.44269504088896340736;
	const double ln2_hi = 0.69314718036912381649;
	const double ln2_lo = 1.90821492927058770002e-10;

	int32_t k = (int32_t)(x * log2e + ((x >= 0.0) ? 0.5 : -0.5));
	double fk = (double)k;
	double r = (x - fk * ln2_hi) - fk * ln2_lo;

	double p = 1.0 / 39916800.0;
	p = p * r + 1.0 / 3628800.0;
	p = p * r + 1.0 / 362880.0;
	p = p * r + 1.0 / 40320.0;
	p = p * r + 1.0 / 5040.0;
	p = p * r + 1.0 / 720.0;
	p = p * r + 1.0 / 120.0;
	p = p * r + 1.0 / 24.0;
	p = p * r + 1.0 / 6.0;
	p = p * r + 0.5;
	p = p * r + 1.0;
	p = p * r + 1.0;

	dbl_bits_t scale;
	scale.w[0] = (uint32_t)(k + 1023) << 20;
	scale.w[1] = 0u;
	return p * scale.d;
}

static NOINLINE double bench_log(double x) {
	const double ln2_hi = 0.69314718036912381649;
	const double ln2_lo = 1.90821492927058770002e-10;
	const double sqrt2  = 1.41421356237309504880;

	dbl_bits_t u;
	u.d = x;
	int32_t e = (int32_t)((u.w[0] >> 20) & 0x7FFu) - 1023;
	u.w[0] = (u.w[0] & 0x000FFFFFu) | 0x3FF00000u;
	double m = u.d;
	if (m > sqrt2) {
		m *= 0.5;
		e += 1;
	}

	double s = (m - 1.0) / (m + 1.0);
	double s2 = s * s;
	double p = 1.0 / 15.0;
	p = p * s2 + 1.0 / 13.0;
	p = p * s2 + 1.0 / 11.0;
	p = p * s2 + 1.0 / 9.0;
	p = p * s2 + 1.0 / 7.0;
	p = p * s2 + 1.0 / 5.0;
	p = p * s2 + 1.0 / 3.0;
	p = p * s2 + 1.0;
	double fe = (double)e;
	return (2.0 * s * p) + fe * ln2_lo + fe * ln2_hi;
}

static NOINLINE void pa(double e[4], double t, double t2) {
	for (int j = 0; j < 6; j++) {
		e[0] = (e[0] + e[1] + e[2] - e[3]) * t;
		e[1] = (e[0] + e[1] - e[2] + e[3]) * t;
		e[2] = (e[0] - e[1] + e[2] + e[3]) * t;
		e[3] = (-e[0] + e[1] + e[2] + e[3]) / t2;
	}
}

static NOINLINE void po(double e1[4], int j, int k, int l) {
	e1[j] = e1[k];
	e1[k] = e1[l];
	e1[l] = e1[j];
}

static NOINLINE void p3(double *x, double *y, double *z, double t, double t1, double t2) {
	*x = *y;
	*y = *z;
	*x = t * (*x + *y);
	*y = t1 * (*x + *y);
	*z = (*x + *y) / t2;
}

static double whet_e1[4];

static NOINLINE int whetstone_pass(uint32_t x100, double *out_e1_3, double *out_x, double *out_z, int *out_l) {
	const double t  = 0.49999975;
	const double t0 = t;
	const double t1 = 0.50000025;
	const double t2 = 2.0;

	int32_t n1 = (int32_t)(12u * x100);
	int32_t n2 = (int32_t)(14u * x100);
	int32_t n3 = (int32_t)(345u * x100);
	int32_t n4 = (int32_t)(210u * x100);
	int32_t n5 = (int32_t)(32u * x100);
	int32_t n6 = (int32_t)(899u * x100);
	int32_t n7 = (int32_t)(616u * x100);
	int32_t n8 = (int32_t)(93u * x100);
	int32_t n1mult = 10;

	double x1 = 1.0, x2 = -1.0, x3 = -1.0, x4 = -1.0;
	double t_cur = t;

	/* Module 1: Simple identifiers */
	for (int32_t i = 0; i < n1 * n1mult; i++) {
		x1 = (x1 + x2 + x3 - x4) * t_cur;
		x2 = (x1 + x2 - x3 + x4) * t_cur;
		x3 = (x1 - x2 + x3 + x4) * t_cur;
		x4 = (-x1 + x2 + x3 + x4) * t_cur;
	}
	t_cur = 1.0 - t_cur;

	/* Module 2: Array elements */
	whet_e1[0] = 1.0;
	whet_e1[1] = -1.0;
	whet_e1[2] = -1.0;
	whet_e1[3] = -1.0;
	t_cur = t0;
	for (int32_t i = 0; i < n2; i++) {
		pa(whet_e1, t_cur, t2);
	}
	t_cur = 1.0 - t_cur;

	/* Module 3: Conditional jumps */
	int j = 1;
	for (int32_t i = 0; i < n3; i++) {
		if (j == 1)
			j = 2;
		else
			j = 3;
		if (j > 2)
			j = 0;
		else
			j = 1;
		if (j < 1)
			j = 1;
		else
			j = 0;
	}

	/* Module 4: Integer arithmetic */
	j = 1;
	int k = 2;
	int l = 3;
	for (int32_t i = 0; i < n4; i++) {
		j = j * (k - j) * (l - k);
		k = l * k - (l - j) * k;
		l = (l - k) * (k + j);
		whet_e1[l - 2] = (double)(j + k + l);
		whet_e1[k - 2] = (double)(j * k * l);
	}

	/* Module 5: Trig functions */
	double x = 0.5;
	double y = 0.5;
	t_cur = t0;
	for (int32_t i = 1; i <= n5; i++) {
		x = t_cur * bench_atan(t2 * bench_sin(x) * bench_cos(x) /
			(bench_cos(x + y) + bench_cos(x - y) - 1.0));
		y = t_cur * bench_atan(t2 * bench_sin(y) * bench_cos(y) /
			(bench_cos(x + y) + bench_cos(x - y) - 1.0));
	}
	t_cur = 1.0 - t_cur;

	/* Module 6: Procedure calls */
	x = 1.0;
	y = 1.0;
	double z = 1.0;
	for (int32_t i = 0; i < n6; i++) {
		p3(&x, &y, &z, t0, t1, t2);
	}

	/* Module 7: Array references */
	j = 0;
	k = 1;
	l = 2;
	whet_e1[0] = 1.0;
	whet_e1[1] = 2.0;
	whet_e1[2] = 3.0;
	for (int32_t i = 0; i < n7; i++) {
		po(whet_e1, j, k, l);
	}

	/* Module 8: Standard functions */
	x = 0.75;
	for (int32_t i = 0; i < n8; i++) {
		x = bench_sqrt(bench_exp(bench_log(x) / t1));
	}

	*out_e1_3 = whet_e1[3] + x1 + x2 + x3 + x4;
	*out_x = x;
	*out_z = z;
	*out_l = l;
	return 0;
}

int run_whetstone_bench(uint32_t warmup_passes, uint32_t meas_passes, uint32_t x100) {
	double e1_3 = 0.0, x = 0.0, z = 0.0;
	int l = 0;

	/* Warmup L1I, L1D, BTB, RAS */
	for (uint32_t p = 0; p < warmup_passes; p++) {
		whetstone_pass(x100, &e1_3, &x, &z, &l);
	}

	bench_mark(CMD_WHET_BEGIN, meas_passes, x100);
	for (uint32_t p = 0; p < meas_passes; p++) {
		whetstone_pass(x100, &e1_3, &x, &z, &l);
	}
	/* Pack upper 32 bits of final x as checksum */
	dbl_bits_t chk;
	chk.d = x;
	bench_mark(CMD_WHET_END, meas_passes, chk.w[0]);

	/* Verify numeric sanity (x stays bounded in (0.70, 0.90), z == 1.0, l == 2) */
	if (l != 2) return 1;
	if (!(z > 0.999 && z < 1.001)) return 2;
	if (!(x > 0.70 && x < 0.95)) return 3;
	if (!(bench_fabs(e1_3) < 1.0e6)) return 4;

	return 0;
}
