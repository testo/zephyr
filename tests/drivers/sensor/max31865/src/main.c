/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/ztest.h>

#include "max31865.h"
#include "max31865_emul.h"

#define MAX31865_NODE DT_NODELABEL(max31865)

#define R_REF  DT_PROP(MAX31865_NODE, resistance_reference)
#define R_ZERO DT_PROP(MAX31865_NODE, resistance_at_zero)

static const struct device *const sensor_dev = DEVICE_DT_GET(MAX31865_NODE);
static const struct emul *const emul = EMUL_DT_GET(MAX31865_NODE);

SENSOR_DT_READ_IODEV(temp_iodev, MAX31865_NODE, {SENSOR_CHAN_AMBIENT_TEMP, 0});
SENSOR_DT_READ_IODEV(humidity_iodev, MAX31865_NODE, {SENSOR_CHAN_HUMIDITY, 0});

/*
 * The completion is posted before the work queue thread frees its SQE, so back-to-back reads
 * need a second SQE while the previous one is still being released.
 */
RTIO_DEFINE(max31865_rtio, 2, 2);

static const struct sensor_chan_spec temp_chan = {SENSOR_CHAN_AMBIENT_TEMP, 0};

static uint16_t rtd_code(double ohms)
{
	return (uint16_t)(ohms / R_REF * 32768.0 + 0.5);
}

static double fetch_temperature(void)
{
	struct sensor_value val;

	zassert_ok(sensor_sample_fetch(sensor_dev));
	zassert_ok(sensor_channel_get(sensor_dev, SENSOR_CHAN_AMBIENT_TEMP, &val));

	return sensor_value_to_double(&val);
}

static double read_temperature(void)
{
	const struct sensor_decoder_api *decoder;
	struct sensor_q31_data data;
	uint8_t buf[32] __aligned(8);
	uint32_t fit = 0;

	zassert_ok(sensor_get_decoder(sensor_dev, &decoder));
	zassert_ok(sensor_read(&temp_iodev, &max31865_rtio, buf, sizeof(buf)));
	zassert_equal(decoder->decode(buf, temp_chan, &fit, 1, &data), 1);
	zassert_equal(data.header.reading_count, 1);

	/* No further frames in the buffer */
	zassert_equal(decoder->decode(buf, temp_chan, &fit, 1, &data), 0);

	return ldexp((double)data.readings[0].temperature, data.shift - 31);
}

static void max31865_before(void *fixture)
{
	ARG_UNUSED(fixture);

	max31865_emul_set_fault(emul, 0);
	max31865_emul_set_rtd(emul, rtd_code(R_ZERO));
}

ZTEST_SUITE(max31865, NULL, NULL, max31865_before, NULL, NULL);

ZTEST(max31865, test_fetch_get_zero_degrees)
{
	zassert_within(fetch_temperature(), 0.0, 0.05);
}

ZTEST(max31865, test_read_decode_zero_degrees)
{
	zassert_within(read_temperature(), 0.0, 0.05);
}

ZTEST(max31865, test_callendar_van_dusen)
{
	/* Pt100 resistances of the IEC 60751 table */
	static const struct {
		double ohms;
		double celsius;
	} points[] = {
		{18.52, -200.0}, {60.26, -100.0}, {138.51, 100.0}, {247.09, 400.0}, {390.48, 850.0},
	};

	ARRAY_FOR_EACH(points, i) {
		max31865_emul_set_rtd(emul, rtd_code(points[i].ohms));
		zassert_within(fetch_temperature(), points[i].celsius, 0.1, "point %zu", i);
		zassert_within(read_temperature(), points[i].celsius, 0.1, "point %zu", i);
	}
}

ZTEST(max31865, test_read_decode_matches_fetch_get)
{
	static const double ohms[] = {20.0, 80.0, 100.0, 138.5, 300.0, 420.0};

	ARRAY_FOR_EACH(ohms, i) {
		max31865_emul_set_rtd(emul, rtd_code(ohms[i]));
		zassert_within(read_temperature(), fetch_temperature(), 1e-3, "sample %zu", i);
	}
}

ZTEST(max31865, test_vbias_off_after_read)
{
	(void)read_temperature();
	zassert_equal(max31865_emul_get_reg(emul, REG_CONFIG) & BIT(7), 0, "VBIAS left on");
}

ZTEST(max31865, test_fault_fetch)
{
	max31865_emul_set_fault(emul, MAX31865_FAULT_HIGH_THRESHOLD);

	zassert_equal(sensor_sample_fetch(sensor_dev), -EIO);
	zassert_equal(max31865_emul_get_reg(emul, REG_FAULT_STATUS), 0, "fault not cleared");

	/* The next conversion succeeds again */
	zassert_within(fetch_temperature(), 0.0, 0.05);
}

ZTEST(max31865, test_fault_read)
{
	uint8_t buf[32] __aligned(8);

	max31865_emul_set_fault(emul, MAX31865_FAULT_LOW_THRESHOLD);

	zassert_equal(sensor_read(&temp_iodev, &max31865_rtio, buf, sizeof(buf)), -EIO);
	zassert_equal(max31865_emul_get_reg(emul, REG_FAULT_STATUS), 0, "fault not cleared");

	/* The next conversion succeeds again */
	zassert_within(read_temperature(), 0.0, 0.05);
}

ZTEST(max31865, test_read_unsupported_channel)
{
	uint8_t buf[32] __aligned(8);

	zassert_equal(sensor_read(&humidity_iodev, &max31865_rtio, buf, sizeof(buf)), -ENOTSUP);
}

ZTEST(max31865, test_decoder_channels)
{
	const struct sensor_chan_spec humidity_chan = {SENSOR_CHAN_HUMIDITY, 0};
	const struct sensor_decoder_api *decoder;
	uint8_t buf[32] __aligned(8) = {0};
	uint16_t frame_count;
	size_t base_size;
	size_t frame_size;

	zassert_ok(sensor_get_decoder(sensor_dev, &decoder));

	zassert_ok(decoder->get_frame_count(buf, temp_chan, &frame_count));
	zassert_equal(frame_count, 1);
	zassert_equal(decoder->get_frame_count(buf, humidity_chan, &frame_count), -ENOTSUP);

	zassert_ok(decoder->get_size_info(temp_chan, &base_size, &frame_size));
	zassert_equal(base_size, sizeof(struct sensor_q31_data));
	zassert_equal(frame_size, sizeof(struct sensor_q31_sample_data));
	zassert_equal(decoder->get_size_info(humidity_chan, &base_size, &frame_size), -ENOTSUP);
}
