/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Reference functions and inverse functions of the letter designated
 * thermocouple types on the ITS-90.
 *
 * The coefficients are those of the NIST ITS-90 Thermocouple Database (NIST
 * Standard Reference Database 60, file allcoeff.tab), in its units of
 * millivolts and degrees Celsius and with its digits. The reference functions
 * are the ones of IEC 60584-1.
 *
 * Double precision is needed: in single precision the reference functions of
 * the types E and T, polynomials of order 13 and 14, are off by more than 1 K
 * at their cold end, and the inverse functions of the types R and S lose
 * 0.03 K.
 */

#include <errno.h>
#include <math.h>
#include <stdint.h>

#include <zephyr/sys/util.h>

#include "thermocouple.h"

struct its90_section {
	/* Upper limit: degrees Celsius (reference function) or millivolts (inverse function) */
	double max;
	/* Polynomial coefficients, constant term first */
	const double *coeff;
	uint8_t count;
};

#define ITS90_SECTION(_max, _coeff)                                                                \
	{                                                                                          \
		.max = _max,                                                                       \
		.coeff = _coeff,                                                                   \
		.count = ARRAY_SIZE(_coeff),                                                       \
	}

struct its90_type {
	/* Lower limit of the reference function in degrees Celsius */
	double ref_min;
	/* Lower limit of the inverse function in millivolts */
	double inv_min;
	const struct its90_section *ref;
	const struct its90_section *inv;
	uint8_t ref_count;
	uint8_t inv_count;
};

/*
 * The outer voltage limits of the inverse functions are widened by 0.001 mV,
 * the resolution they are published with, so that the voltages of the outer
 * temperature limits are inside.
 */

/* One coefficient per line, as in the database */
/* clang-format off */
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(b)
/* Type B reference function, 0 to 630.615 degrees Celsius */
static const double its90_b_ref0[] = {
	0.000000000000E+00,
	-0.246508183460E-03,
	0.590404211710E-05,
	-0.132579316360E-08,
	0.156682919010E-11,
	-0.169445292400E-14,
	0.629903470940E-18,
};

/* Type B reference function, 630.615 to 1820 degrees Celsius */
static const double its90_b_ref1[] = {
	-0.389381686210E+01,
	0.285717474700E-01,
	-0.848851047850E-04,
	0.157852801640E-06,
	-0.168353448640E-09,
	0.111097940130E-12,
	-0.445154310330E-16,
	0.989756408210E-20,
	-0.937913302890E-24,
};

/* Type B inverse function, 0.291 to 2.431 mV
 * (250 to 700 degrees Celsius), error of the approximation -0.02 to 0.03 K
 */
static const double its90_b_inv0[] = {
	9.8423321E+01,
	6.9971500E+02,
	-8.4765304E+02,
	1.0052644E+03,
	-8.3345952E+02,
	4.5508542E+02,
	-1.5523037E+02,
	2.9886750E+01,
	-2.4742860E+00,
};

/* Type B inverse function, 2.431 to 13.82 mV
 * (700 to 1820 degrees Celsius), error of the approximation -0.01 to 0.02 K
 */
static const double its90_b_inv1[] = {
	2.1315071E+02,
	2.8510504E+02,
	-5.2742887E+01,
	9.9160804E+00,
	-1.2965303E+00,
	1.1195870E-01,
	-6.0625199E-03,
	1.8661696E-04,
	-2.4878585E-06,
};

static const struct its90_section its90_b_ref[] = {
	ITS90_SECTION(630.615, its90_b_ref0),
	ITS90_SECTION(1820, its90_b_ref1),
};

static const struct its90_section its90_b_inv[] = {
	ITS90_SECTION(2.431, its90_b_inv0),
	ITS90_SECTION(13.821, its90_b_inv1),
};

static const struct its90_type its90_b = {
	.ref_min = 0,
	.inv_min = 0.290,
	.ref = its90_b_ref,
	.ref_count = ARRAY_SIZE(its90_b_ref),
	.inv = its90_b_inv,
	.inv_count = ARRAY_SIZE(its90_b_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(b) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(e)
/* Type E reference function, -270 to 0 degrees Celsius */
static const double its90_e_ref0[] = {
	0.000000000000E+00,
	0.586655087080E-01,
	0.454109771240E-04,
	-0.779980486860E-06,
	-0.258001608430E-07,
	-0.594525830570E-09,
	-0.932140586670E-11,
	-0.102876055340E-12,
	-0.803701236210E-15,
	-0.439794973910E-17,
	-0.164147763550E-19,
	-0.396736195160E-22,
	-0.558273287210E-25,
	-0.346578420130E-28,
};

/* Type E reference function, 0 to 1000 degrees Celsius */
static const double its90_e_ref1[] = {
	0.000000000000E+00,
	0.586655087100E-01,
	0.450322755820E-04,
	0.289084072120E-07,
	-0.330568966520E-09,
	0.650244032700E-12,
	-0.191974955040E-15,
	-0.125366004970E-17,
	0.214892175690E-20,
	-0.143880417820E-23,
	0.359608994810E-27,
};

/* Type E inverse function, -8.825 to 0 mV
 * (-200 to 0 degrees Celsius), error of the approximation -0.01 to 0.03 K
 */
static const double its90_e_inv0[] = {
	0.0000000E+00,
	1.6977288E+01,
	-4.3514970E-01,
	-1.5859697E-01,
	-9.2502871E-02,
	-2.6084314E-02,
	-4.1360199E-03,
	-3.4034030E-04,
	-1.1564890E-05,
};

/* Type E inverse function, 0 to 76.373 mV
 * (0 to 1000 degrees Celsius), error of the approximation -0.02 to 0.02 K
 */
static const double its90_e_inv1[] = {
	0.0000000E+00,
	1.7057035E+01,
	-2.3301759E-01,
	6.5435585E-03,
	-7.3562749E-05,
	-1.7896001E-06,
	8.4036165E-08,
	-1.3735879E-09,
	1.0629823E-11,
	-3.2447087E-14,
};

static const struct its90_section its90_e_ref[] = {
	ITS90_SECTION(0, its90_e_ref0),
	ITS90_SECTION(1000, its90_e_ref1),
};

static const struct its90_section its90_e_inv[] = {
	ITS90_SECTION(0.000, its90_e_inv0),
	ITS90_SECTION(76.374, its90_e_inv1),
};

static const struct its90_type its90_e = {
	.ref_min = -270,
	.inv_min = -8.826,
	.ref = its90_e_ref,
	.ref_count = ARRAY_SIZE(its90_e_ref),
	.inv = its90_e_inv,
	.inv_count = ARRAY_SIZE(its90_e_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(e) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(j)
/* Type J reference function, -210 to 760 degrees Celsius */
static const double its90_j_ref0[] = {
	0.000000000000E+00,
	0.503811878150E-01,
	0.304758369300E-04,
	-0.856810657200E-07,
	0.132281952950E-09,
	-0.170529583370E-12,
	0.209480906970E-15,
	-0.125383953360E-18,
	0.156317256970E-22,
};

/* Type J reference function, 760 to 1200 degrees Celsius */
static const double its90_j_ref1[] = {
	0.296456256810E+03,
	-0.149761277860E+01,
	0.317871039240E-02,
	-0.318476867010E-05,
	0.157208190040E-08,
	-0.306913690560E-12,
};

/* Type J inverse function, -8.095 to 0 mV
 * (-210 to 0 degrees Celsius), error of the approximation -0.05 to 0.03 K
 */
static const double its90_j_inv0[] = {
	0.0000000E+00,
	1.9528268E+01,
	-1.2286185E+00,
	-1.0752178E+00,
	-5.9086933E-01,
	-1.7256713E-01,
	-2.8131513E-02,
	-2.3963370E-03,
	-8.3823321E-05,
};

/* Type J inverse function, 0 to 42.919 mV
 * (0 to 760 degrees Celsius), error of the approximation -0.04 to 0.04 K
 */
static const double its90_j_inv1[] = {
	0.000000E+00,
	1.978425E+01,
	-2.001204E-01,
	1.036969E-02,
	-2.549687E-04,
	3.585153E-06,
	-5.344285E-08,
	5.099890E-10,
};

/* Type J inverse function, 42.919 to 69.553 mV
 * (760 to 1200 degrees Celsius), error of the approximation -0.04 to 0.03 K
 */
static const double its90_j_inv2[] = {
	-3.11358187E+03,
	3.00543684E+02,
	-9.94773230E+00,
	1.70276630E-01,
	-1.43033468E-03,
	4.73886084E-06,
};

static const struct its90_section its90_j_ref[] = {
	ITS90_SECTION(760, its90_j_ref0),
	ITS90_SECTION(1200, its90_j_ref1),
};

static const struct its90_section its90_j_inv[] = {
	ITS90_SECTION(0.000, its90_j_inv0),
	ITS90_SECTION(42.919, its90_j_inv1),
	ITS90_SECTION(69.554, its90_j_inv2),
};

static const struct its90_type its90_j = {
	.ref_min = -210,
	.inv_min = -8.096,
	.ref = its90_j_ref,
	.ref_count = ARRAY_SIZE(its90_j_ref),
	.inv = its90_j_inv,
	.inv_count = ARRAY_SIZE(its90_j_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(j) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(k)
/* Type K reference function, -270 to 0 degrees Celsius */
static const double its90_k_ref0[] = {
	0.000000000000E+00,
	0.394501280250E-01,
	0.236223735980E-04,
	-0.328589067840E-06,
	-0.499048287770E-08,
	-0.675090591730E-10,
	-0.574103274280E-12,
	-0.310888728940E-14,
	-0.104516093650E-16,
	-0.198892668780E-19,
	-0.163226974860E-22,
};

/* Type K reference function, 0 to 1372 degrees Celsius */
static const double its90_k_ref1[] = {
	-0.176004136860E-01,
	0.389212049750E-01,
	0.185587700320E-04,
	-0.994575928740E-07,
	0.318409457190E-09,
	-0.560728448890E-12,
	0.560750590590E-15,
	-0.320207200030E-18,
	0.971511471520E-22,
	-0.121047212750E-25,
};

/* Type K inverse function, -5.891 to 0 mV
 * (-200 to 0 degrees Celsius), error of the approximation -0.02 to 0.04 K
 */
static const double its90_k_inv0[] = {
	0.0000000E+00,
	2.5173462E+01,
	-1.1662878E+00,
	-1.0833638E+00,
	-8.9773540E-01,
	-3.7342377E-01,
	-8.6632643E-02,
	-1.0450598E-02,
	-5.1920577E-04,
};

/* Type K inverse function, 0 to 20.644 mV
 * (0 to 500 degrees Celsius), error of the approximation -0.05 to 0.04 K
 */
static const double its90_k_inv1[] = {
	0.000000E+00,
	2.508355E+01,
	7.860106E-02,
	-2.503131E-01,
	8.315270E-02,
	-1.228034E-02,
	9.804036E-04,
	-4.413030E-05,
	1.057734E-06,
	-1.052755E-08,
};

/* Type K inverse function, 20.644 to 54.886 mV
 * (500 to 1372 degrees Celsius), error of the approximation -0.05 to 0.06 K
 */
static const double its90_k_inv2[] = {
	-1.318058E+02,
	4.830222E+01,
	-1.646031E+00,
	5.464731E-02,
	-9.650715E-04,
	8.802193E-06,
	-3.110810E-08,
};

static const struct its90_section its90_k_ref[] = {
	ITS90_SECTION(0, its90_k_ref0),
	ITS90_SECTION(1372, its90_k_ref1),
};

static const struct its90_section its90_k_inv[] = {
	ITS90_SECTION(0.000, its90_k_inv0),
	ITS90_SECTION(20.644, its90_k_inv1),
	ITS90_SECTION(54.887, its90_k_inv2),
};

static const struct its90_type its90_k = {
	.ref_min = -270,
	.inv_min = -5.892,
	.ref = its90_k_ref,
	.ref_count = ARRAY_SIZE(its90_k_ref),
	.inv = its90_k_inv,
	.inv_count = ARRAY_SIZE(its90_k_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(k) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(n)
/* Type N reference function, -270 to 0 degrees Celsius */
static const double its90_n_ref0[] = {
	0.000000000000E+00,
	0.261591059620E-01,
	0.109574842280E-04,
	-0.938411115540E-07,
	-0.464120397590E-10,
	-0.263033577160E-11,
	-0.226534380030E-13,
	-0.760893007910E-16,
	-0.934196678350E-19,
};

/* Type N reference function, 0 to 1300 degrees Celsius */
static const double its90_n_ref1[] = {
	0.000000000000E+00,
	0.259293946010E-01,
	0.157101418800E-04,
	0.438256272370E-07,
	-0.252611697940E-09,
	0.643118193390E-12,
	-0.100634715190E-14,
	0.997453389920E-18,
	-0.608632456070E-21,
	0.208492293390E-24,
	-0.306821961510E-28,
};

/* Type N inverse function, -3.99 to 0 mV
 * (-200 to 0 degrees Celsius), error of the approximation -0.02 to 0.03 K
 */
static const double its90_n_inv0[] = {
	0.0000000E+00,
	3.8436847E+01,
	1.1010485E+00,
	5.2229312E+00,
	7.2060525E+00,
	5.8488586E+00,
	2.7754916E+00,
	7.7075166E-01,
	1.1582665E-01,
	7.3138868E-03,
};

/* Type N inverse function, 0 to 20.613 mV
 * (0 to 600 degrees Celsius), error of the approximation -0.02 to 0.03 K
 */
static const double its90_n_inv1[] = {
	0.00000E+00,
	3.86896E+01,
	-1.08267E+00,
	4.70205E-02,
	-2.12169E-06,
	-1.17272E-04,
	5.39280E-06,
	-7.98156E-08,
};

/* Type N inverse function, 20.613 to 47.513 mV
 * (600 to 1300 degrees Celsius), error of the approximation -0.04 to 0.02 K
 */
static const double its90_n_inv2[] = {
	1.972485E+01,
	3.300943E+01,
	-3.915159E-01,
	9.855391E-03,
	-1.274371E-04,
	7.767022E-07,
};

static const struct its90_section its90_n_ref[] = {
	ITS90_SECTION(0, its90_n_ref0),
	ITS90_SECTION(1300, its90_n_ref1),
};

static const struct its90_section its90_n_inv[] = {
	ITS90_SECTION(0.000, its90_n_inv0),
	ITS90_SECTION(20.613, its90_n_inv1),
	ITS90_SECTION(47.514, its90_n_inv2),
};

static const struct its90_type its90_n = {
	.ref_min = -270,
	.inv_min = -3.991,
	.ref = its90_n_ref,
	.ref_count = ARRAY_SIZE(its90_n_ref),
	.inv = its90_n_inv,
	.inv_count = ARRAY_SIZE(its90_n_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(n) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(r)
/* Type R reference function, -50 to 1064.18 degrees Celsius */
static const double its90_r_ref0[] = {
	0.000000000000E+00,
	0.528961729765E-02,
	0.139166589782E-04,
	-0.238855693017E-07,
	0.356916001063E-10,
	-0.462347666298E-13,
	0.500777441034E-16,
	-0.373105886191E-19,
	0.157716482367E-22,
	-0.281038625251E-26,
};

/* Type R reference function, 1064.18 to 1664.5 degrees Celsius */
static const double its90_r_ref1[] = {
	0.295157925316E+01,
	-0.252061251332E-02,
	0.159564501865E-04,
	-0.764085947576E-08,
	0.205305291024E-11,
	-0.293359668173E-15,
};

/* Type R reference function, 1664.5 to 1768.1 degrees Celsius */
static const double its90_r_ref2[] = {
	0.152232118209E+03,
	-0.268819888545E+00,
	0.171280280471E-03,
	-0.345895706453E-07,
	-0.934633971046E-14,
};

/* Type R inverse function, -0.226 to 1.923 mV
 * (-50 to 250 degrees Celsius), error of the approximation -0.02 to 0.02 K
 */
static const double its90_r_inv0[] = {
	0.0000000E+00,
	1.8891380E+02,
	-9.3835290E+01,
	1.3068619E+02,
	-2.2703580E+02,
	3.5145659E+02,
	-3.8953900E+02,
	2.8239471E+02,
	-1.2607281E+02,
	3.1353611E+01,
	-3.3187769E+00,
};

/* Type R inverse function, 1.923 to 13.228 mV
 * (250 to 1200 degrees Celsius), error of the approximation -0.005 to 0.005 K
 */
static const double its90_r_inv1[] = {
	1.334584505E+01,
	1.472644573E+02,
	-1.844024844E+01,
	4.031129726E+00,
	-6.249428360E-01,
	6.468412046E-02,
	-4.458750426E-03,
	1.994710149E-04,
	-5.313401790E-06,
	6.481976217E-08,
};

/* Type R inverse function, 11.361 to 19.739 mV
 * (1064 to 1664.5 degrees Celsius), error of the approximation -0.0005 to 0.001 K
 */
static const double its90_r_inv2[] = {
	-8.199599416E+01,
	1.553962042E+02,
	-8.342197663E+00,
	4.279433549E-01,
	-1.191577910E-02,
	1.492290091E-04,
};

/* Type R inverse function, 19.739 to 21.103 mV
 * (1664.5 to 1768.1 degrees Celsius), error of the approximation -0.001 to 0.002 K
 */
static const double its90_r_inv3[] = {
	3.406177836E+04,
	-7.023729171E+03,
	5.582903813E+02,
	-1.952394635E+01,
	2.560740231E-01,
};

static const struct its90_section its90_r_ref[] = {
	ITS90_SECTION(1064.18, its90_r_ref0),
	ITS90_SECTION(1664.5, its90_r_ref1),
	ITS90_SECTION(1768.1, its90_r_ref2),
};

static const struct its90_section its90_r_inv[] = {
	ITS90_SECTION(1.923, its90_r_inv0),
	ITS90_SECTION(13.228, its90_r_inv1),
	ITS90_SECTION(19.739, its90_r_inv2),
	ITS90_SECTION(21.104, its90_r_inv3),
};

static const struct its90_type its90_r = {
	.ref_min = -50,
	.inv_min = -0.227,
	.ref = its90_r_ref,
	.ref_count = ARRAY_SIZE(its90_r_ref),
	.inv = its90_r_inv,
	.inv_count = ARRAY_SIZE(its90_r_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(r) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(s)
/* Type S reference function, -50 to 1064.18 degrees Celsius */
static const double its90_s_ref0[] = {
	0.000000000000E+00,
	0.540313308631E-02,
	0.125934289740E-04,
	-0.232477968689E-07,
	0.322028823036E-10,
	-0.331465196389E-13,
	0.255744251786E-16,
	-0.125068871393E-19,
	0.271443176145E-23,
};

/* Type S reference function, 1064.18 to 1664.5 degrees Celsius */
static const double its90_s_ref1[] = {
	0.132900444085E+01,
	0.334509311344E-02,
	0.654805192818E-05,
	-0.164856259209E-08,
	0.129989605174E-13,
};

/* Type S reference function, 1664.5 to 1768.1 degrees Celsius */
static const double its90_s_ref2[] = {
	0.146628232636E+03,
	-0.258430516752E+00,
	0.163693574641E-03,
	-0.330439046987E-07,
	-0.943223690612E-14,
};

/* Type S inverse function, -0.235 to 1.874 mV
 * (-50 to 250 degrees Celsius), error of the approximation -0.02 to 0.02 K
 */
static const double its90_s_inv0[] = {
	0.00000000E+00,
	1.84949460E+02,
	-8.00504062E+01,
	1.02237430E+02,
	-1.52248592E+02,
	1.88821343E+02,
	-1.59085941E+02,
	8.23027880E+01,
	-2.34181944E+01,
	2.79786260E+00,
};

/* Type S inverse function, 1.874 to 11.95 mV
 * (250 to 1200 degrees Celsius), error of the approximation -0.01 to 0.01 K
 */
static const double its90_s_inv1[] = {
	1.291507177E+01,
	1.466298863E+02,
	-1.534713402E+01,
	3.145945973E+00,
	-4.163257839E-01,
	3.187963771E-02,
	-1.291637500E-03,
	2.183475087E-05,
	-1.447379511E-07,
	8.211272125E-09,
};

/* Type S inverse function, 10.332 to 17.536 mV
 * (1064 to 1664.5 degrees Celsius), error of the approximation -0.0002 to 0.0002 K
 */
static const double its90_s_inv2[] = {
	-8.087801117E+01,
	1.621573104E+02,
	-8.536869453E+00,
	4.719686976E-01,
	-1.441693666E-02,
	2.081618890E-04,
};

/* Type S inverse function, 17.536 to 18.693 mV
 * (1664.5 to 1768.1 degrees Celsius), error of the approximation -0.002 to 0.002 K
 */
static const double its90_s_inv3[] = {
	5.333875126E+04,
	-1.235892298E+04,
	1.092657613E+03,
	-4.265693686E+01,
	6.247205420E-01,
};

static const struct its90_section its90_s_ref[] = {
	ITS90_SECTION(1064.18, its90_s_ref0),
	ITS90_SECTION(1664.5, its90_s_ref1),
	ITS90_SECTION(1768.1, its90_s_ref2),
};

static const struct its90_section its90_s_inv[] = {
	ITS90_SECTION(1.874, its90_s_inv0),
	ITS90_SECTION(11.950, its90_s_inv1),
	ITS90_SECTION(17.536, its90_s_inv2),
	ITS90_SECTION(18.694, its90_s_inv3),
};

static const struct its90_type its90_s = {
	.ref_min = -50,
	.inv_min = -0.236,
	.ref = its90_s_ref,
	.ref_count = ARRAY_SIZE(its90_s_ref),
	.inv = its90_s_inv,
	.inv_count = ARRAY_SIZE(its90_s_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(s) */

#if THERMOCOUPLE_ANY_INST_HAS_TYPE(t)
/* Type T reference function, -270 to 0 degrees Celsius */
static const double its90_t_ref0[] = {
	0.000000000000E+00,
	0.387481063640E-01,
	0.441944343470E-04,
	0.118443231050E-06,
	0.200329735540E-07,
	0.901380195590E-09,
	0.226511565930E-10,
	0.360711542050E-12,
	0.384939398830E-14,
	0.282135219250E-16,
	0.142515947790E-18,
	0.487686622860E-21,
	0.107955392700E-23,
	0.139450270620E-26,
	0.797951539270E-30,
};

/* Type T reference function, 0 to 400 degrees Celsius */
static const double its90_t_ref1[] = {
	0.000000000000E+00,
	0.387481063640E-01,
	0.332922278800E-04,
	0.206182434040E-06,
	-0.218822568460E-08,
	0.109968809280E-10,
	-0.308157587720E-13,
	0.454791352900E-16,
	-0.275129016730E-19,
};

/* Type T inverse function, -5.603 to 0 mV
 * (-200 to 0 degrees Celsius), error of the approximation -0.02 to 0.04 K
 */
static const double its90_t_inv0[] = {
	0.0000000E+00,
	2.5949192E+01,
	-2.1316967E-01,
	7.9018692E-01,
	4.2527777E-01,
	1.3304473E-01,
	2.0241446E-02,
	1.2668171E-03,
};

/* Type T inverse function, 0 to 20.872 mV
 * (0 to 400 degrees Celsius), error of the approximation -0.03 to 0.03 K
 */
static const double its90_t_inv1[] = {
	0.000000E+00,
	2.592800E+01,
	-7.602961E-01,
	4.637791E-02,
	-2.165394E-03,
	6.048144E-05,
	-7.293422E-07,
};

static const struct its90_section its90_t_ref[] = {
	ITS90_SECTION(0, its90_t_ref0),
	ITS90_SECTION(400, its90_t_ref1),
};

static const struct its90_section its90_t_inv[] = {
	ITS90_SECTION(0.000, its90_t_inv0),
	ITS90_SECTION(20.873, its90_t_inv1),
};

static const struct its90_type its90_t = {
	.ref_min = -270,
	.inv_min = -5.604,
	.ref = its90_t_ref,
	.ref_count = ARRAY_SIZE(its90_t_ref),
	.inv = its90_t_inv,
	.inv_count = ARRAY_SIZE(its90_t_inv),
};
#endif /* THERMOCOUPLE_ANY_INST_HAS_TYPE(t) */

/* clang-format on */

/* Exponential term of the type K reference function above 0 degrees Celsius */
#define ITS90_K_A0 0.118597600000E+00
#define ITS90_K_A1 -0.118343200000E-03
#define ITS90_K_A2 0.126968600000E+03

static const struct its90_type *const its90_types[THERMOCOUPLE_TYPE_COUNT] = {
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(b)
	[THERMOCOUPLE_TYPE_B] = &its90_b,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(e)
	[THERMOCOUPLE_TYPE_E] = &its90_e,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(j)
	[THERMOCOUPLE_TYPE_J] = &its90_j,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(k)
	[THERMOCOUPLE_TYPE_K] = &its90_k,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(n)
	[THERMOCOUPLE_TYPE_N] = &its90_n,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(r)
	[THERMOCOUPLE_TYPE_R] = &its90_r,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(s)
	[THERMOCOUPLE_TYPE_S] = &its90_s,
#endif
#if THERMOCOUPLE_ANY_INST_HAS_TYPE(t)
	[THERMOCOUPLE_TYPE_T] = &its90_t,
#endif
};

static const struct its90_type *its90_get(enum thermocouple_type type)
{
	if ((unsigned int)type >= THERMOCOUPLE_TYPE_COUNT) {
		return NULL;
	}

	return its90_types[type];
}

/* Polynomial of the first section that reaches up to x, x is not below the lower limit */
static int its90_eval(const struct its90_section *sections, uint8_t count, double x, double *result)
{
	for (uint8_t i = 0; i < count; i++) {
		const struct its90_section *section = &sections[i];
		double y;

		if (x > section->max) {
			continue;
		}

		y = section->coeff[section->count - 1];
		for (int k = section->count - 2; k >= 0; k--) {
			y = y * x + section->coeff[k];
		}

		*result = y;

		return 0;
	}

	return -ERANGE;
}

int thermocouple_its90_voltage(enum thermocouple_type type, double celsius, double *millivolts)
{
	const struct its90_type *its90 = its90_get(type);
	int ret;

	if (its90 == NULL) {
		return -ENOTSUP;
	}

	/* The negated comparison also rejects NaN */
	if (!(celsius >= its90->ref_min)) {
		return -ERANGE;
	}

	ret = its90_eval(its90->ref, its90->ref_count, celsius, millivolts);
	if (ret != 0) {
		return ret;
	}

	if ((type == THERMOCOUPLE_TYPE_K) && (celsius > 0.0)) {
		double delta = celsius - ITS90_K_A2;

		*millivolts += ITS90_K_A0 * exp(ITS90_K_A1 * delta * delta);
	}

	return 0;
}

int thermocouple_its90_temperature(enum thermocouple_type type, double millivolts, double *celsius)
{
	const struct its90_type *its90 = its90_get(type);

	if (its90 == NULL) {
		return -ENOTSUP;
	}

	/* The negated comparison also rejects NaN */
	if (!(millivolts >= its90->inv_min)) {
		return -ERANGE;
	}

	return its90_eval(its90->inv, its90->inv_count, millivolts, celsius);
}
