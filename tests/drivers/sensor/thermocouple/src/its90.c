/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <math.h>
#include <stdint.h>

#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "thermocouple_its90.h"

/* The tables of the NIST ITS-90 Thermocouple Database are rounded to 1 uV */
#define TABLE_TOLERANCE_NV              510
/* The largest error of an inverse function is given as 0.06 K */
#define INVERSE_TOLERANCE_MICRO_CELSIUS 70000

struct its90_point {
	int16_t celsius;
	int32_t microvolts;
};

struct its90_range {
	enum thermocouple_type type;
	char letter;
	/* Range of the reference function in degrees Celsius */
	int16_t ref_min;
	int16_t ref_max;
	/* Range of the inverse function in degrees Celsius */
	int16_t inv_min;
	int16_t inv_max;
	/* Points of the table of the type */
	struct its90_point points[14];
};

/* clang-format off */
static const struct its90_range ranges[] = {
	{THERMOCOUPLE_TYPE_B, 'B', 0, 1820, 250, 1820,
	 {{250, 291}, {400, 787}, {630, 1975}, {700, 2431}, {1000, 4834}, {1300, 7848},
	  {1700, 12433}, {1820, 13820}}},
	{THERMOCOUPLE_TYPE_E, 'E', -270, 1000, -200, 1000,
	 {{-200, -8825}, {-100, -5237}, {-50, -2787}, {25, 1495}, {100, 6319}, {250, 17181},
	  {400, 28946}, {630, 47509}, {700, 53112}, {1000, 76373}}},
	{THERMOCOUPLE_TYPE_J, 'J', -210, 1200, -210, 1200,
	 {{-210, -8095}, {-200, -7890}, {-100, -4633}, {-50, -2431}, {25, 1277}, {100, 5269},
	  {250, 13555}, {400, 21848}, {630, 34873}, {700, 39132}, {1000, 57953},
	  {1200, 69553}}},
	{THERMOCOUPLE_TYPE_K, 'K', -270, 1372, -200, 1372,
	 {{-200, -5891}, {-100, -3554}, {-50, -1889}, {25, 1000}, {100, 4096}, {250, 10153},
	  {400, 16397}, {630, 26179}, {700, 29129}, {1000, 41276}, {1300, 52410},
	  {1372, 54886}}},
	{THERMOCOUPLE_TYPE_N, 'N', -270, 1300, -200, 1300,
	 {{-200, -3990}, {-100, -2407}, {-50, -1269}, {25, 659}, {100, 2774}, {250, 7597},
	  {400, 12974}, {630, 21784}, {700, 24527}, {1000, 36256}, {1300, 47513}}},
	{THERMOCOUPLE_TYPE_R, 'R', -50, 1768, -50, 1768,
	 {{-50, -226}, {25, 141}, {100, 647}, {250, 1923}, {400, 3408}, {630, 5926},
	  {700, 6743}, {1000, 10506}, {1300, 14629}, {1700, 20222}, {1768, 21101}}},
	{THERMOCOUPLE_TYPE_S, 'S', -50, 1768, -50, 1768,
	 {{-50, -236}, {25, 143}, {100, 646}, {250, 1874}, {400, 3259}, {630, 5546},
	  {700, 6275}, {1000, 9587}, {1300, 13159}, {1700, 17947}, {1768, 18693}}},
	{THERMOCOUPLE_TYPE_T, 'T', -270, 400, -200, 400,
	 {{-200, -5603}, {-100, -3379}, {-50, -1819}, {25, 992}, {100, 4279}, {250, 12013},
	  {400, 20872}}},
};

/* clang-format on */

ZTEST(thermocouple_its90, test_reference_function_matches_table)
{
	ARRAY_FOR_EACH_PTR(ranges, range) {
		ARRAY_FOR_EACH_PTR(range->points, point) {
			double millivolts;
			int64_t nanovolts;

			if (point->microvolts == 0) {
				/* End of the points */
				break;
			}

			zassert_ok(thermocouple_its90_voltage(range->type, point->celsius,
							      &millivolts));
			nanovolts = (int64_t)(millivolts * 1000000.0);
			zassert_within(nanovolts, (int64_t)point->microvolts * 1000,
				       TABLE_TOLERANCE_NV,
				       "type %c at %d degC: %lld nV, table %d uV", range->letter,
				       point->celsius, nanovolts, point->microvolts);
		}
	}
}

ZTEST(thermocouple_its90, test_reference_function_is_zero_at_zero)
{
	ARRAY_FOR_EACH_PTR(ranges, range) {
		double millivolts;

		zassert_ok(thermocouple_its90_voltage(range->type, 0.0, &millivolts));
		zassert_within((int64_t)(millivolts * 1000000.0), 0, 10, "type %c", range->letter);
	}
}

/* The inverse function has to give back the temperature over its whole range */
ZTEST(thermocouple_its90, test_inverse_function)
{
	ARRAY_FOR_EACH_PTR(ranges, range) {
		for (int celsius = range->inv_min; celsius <= range->inv_max; celsius++) {
			double millivolts;
			double result;
			int64_t micro_celsius;

			zassert_ok(thermocouple_its90_voltage(range->type, celsius, &millivolts));
			zassert_ok(thermocouple_its90_temperature(range->type, millivolts, &result),
				   "type %c at %d degC", range->letter, celsius);
			micro_celsius = (int64_t)(result * 1000000.0);
			zassert_within(micro_celsius, (int64_t)celsius * 1000000,
				       INVERSE_TOLERANCE_MICRO_CELSIUS,
				       "type %c at %d degC: %lld udegC", range->letter, celsius,
				       micro_celsius);
		}
	}
}

ZTEST(thermocouple_its90, test_reference_function_range)
{
	ARRAY_FOR_EACH_PTR(ranges, range) {
		double millivolts;

		zassert_ok(thermocouple_its90_voltage(range->type, range->ref_min, &millivolts));
		zassert_ok(thermocouple_its90_voltage(range->type, range->ref_max, &millivolts));
		zassert_equal(
			thermocouple_its90_voltage(range->type, range->ref_min - 0.2, &millivolts),
			-ERANGE, "type %c", range->letter);
		zassert_equal(
			thermocouple_its90_voltage(range->type, range->ref_max + 0.2, &millivolts),
			-ERANGE, "type %c", range->letter);
		zassert_equal(thermocouple_its90_voltage(range->type, (double)NAN, &millivolts),
			      -ERANGE, "type %c", range->letter);
	}
}

ZTEST(thermocouple_its90, test_inverse_function_range)
{
	ARRAY_FOR_EACH_PTR(ranges, range) {
		double min_millivolts;
		double max_millivolts;
		double celsius;

		zassert_ok(
			thermocouple_its90_voltage(range->type, range->inv_min, &min_millivolts));
		zassert_ok(
			thermocouple_its90_voltage(range->type, range->inv_max, &max_millivolts));

		/* Up to 2 uV outside of the range are accepted, 5 uV are not */
		zassert_equal(thermocouple_its90_temperature(range->type, min_millivolts - 0.005,
							     &celsius),
			      -ERANGE, "type %c", range->letter);
		zassert_equal(thermocouple_its90_temperature(range->type, max_millivolts + 0.005,
							     &celsius),
			      -ERANGE, "type %c", range->letter);
		zassert_equal(thermocouple_its90_temperature(range->type, (double)NAN, &celsius),
			      -ERANGE, "type %c", range->letter);
	}
}

ZTEST(thermocouple_its90, test_unknown_type)
{
	double value;

	zassert_equal(thermocouple_its90_voltage(THERMOCOUPLE_TYPE_COUNT, 0.0, &value), -ENOTSUP);
	zassert_equal(thermocouple_its90_temperature(THERMOCOUPLE_TYPE_COUNT, 0.0, &value),
		      -ENOTSUP);
}

ZTEST_SUITE(thermocouple_its90, NULL, NULL, NULL, NULL, NULL);
