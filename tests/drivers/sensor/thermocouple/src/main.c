/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/adc_emul.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/emul_sensor.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor/generic_emul.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define COLD_JUNCTION DT_NODELABEL(cold_junction)

#define TC_B   DT_NODELABEL(thermocouple_b)
#define TC_K   DT_NODELABEL(thermocouple_k)
#define TC_T   DT_NODELABEL(thermocouple_t)
#define TC_DIE DT_NODELABEL(thermocouple_die)

/* One code of the ADC channels is 1000 / 1024 uV */
#define RAW_FROM_MICROVOLTS(uv) ((int16_t)(((uv) * 1024 + ((uv) < 0 ? -500 : 500)) / 1000))
#define NANOVOLTS_FROM_RAW(raw) ((int64_t)(raw) * 1000000 / 1024)

/*
 * Half a code is 0.5 uV, which is 0.1 K for the least sensitive point below. The inverse
 * functions add up to 0.06 K.
 */
#define TEMPERATURE_TOLERANCE_MICRO_CELSIUS 170000

struct thermocouple {
	const struct device *dev;
	struct adc_dt_spec adc;
	char letter;
	/* A point of the table of the type */
	int16_t celsius;
	int32_t microvolts;
};

#define THERMOCOUPLE(_node, _letter, _celsius, _microvolts)                                        \
	{                                                                                          \
		.dev = DEVICE_DT_GET(_node),                                                       \
		.adc = ADC_DT_SPEC_GET(_node),                                                     \
		.letter = _letter,                                                                 \
		.celsius = _celsius,                                                               \
		.microvolts = _microvolts,                                                         \
	}

static const struct thermocouple thermocouples[] = {
	THERMOCOUPLE(TC_B, 'B', 1000, 4834),
	THERMOCOUPLE(DT_NODELABEL(thermocouple_e), 'E', 250, 17181),
	THERMOCOUPLE(DT_NODELABEL(thermocouple_j), 'J', 400, 21848),
	THERMOCOUPLE(TC_K, 'K', 630, 26179),
	THERMOCOUPLE(DT_NODELABEL(thermocouple_n), 'N', 700, 24527),
	THERMOCOUPLE(DT_NODELABEL(thermocouple_r), 'R', 1300, 14629),
	THERMOCOUPLE(DT_NODELABEL(thermocouple_s), 'S', 1700, 17947),
	THERMOCOUPLE(TC_T, 'T', -200, -5603),
};

static const struct thermocouple type_b = THERMOCOUPLE(TC_B, 'B', 0, 0);
static const struct thermocouple type_k = THERMOCOUPLE(TC_K, 'K', 0, 0);
static const struct thermocouple type_t = THERMOCOUPLE(TC_T, 'T', 0, 0);
static const struct thermocouple type_k_die = THERMOCOUPLE(TC_DIE, 'K', 0, 0);

static const struct emul *const cold_junction = EMUL_DT_GET(COLD_JUNCTION);

static void set_cold_junction(enum sensor_channel chan, int celsius)
{
	const struct sensor_chan_spec chan_spec = {chan, 0};
	/* Shift 8: up to 256 degrees Celsius */
	q31_t value = celsius * (int32_t)BIT(31 - 8);

	zassert_ok(emul_sensor_backend_set_channel(cold_junction, chan_spec, &value, 8));
}

static void set_raw(const struct thermocouple *tc, int16_t raw)
{
	/* A differential channel of the ADC emulator passes the raw code on */
	zassert_ok(adc_emul_const_raw_value_set(tc->adc.dev, tc->adc.channel_id, (uint16_t)raw));
}

static int fetch_micro(const struct thermocouple *tc, enum sensor_channel chan, int64_t *micro)
{
	struct sensor_value val;
	int ret;

	ret = sensor_sample_fetch(tc->dev);
	if (ret != 0) {
		return ret;
	}

	ret = sensor_channel_get(tc->dev, chan, &val);
	if (ret != 0) {
		return ret;
	}

	*micro = sensor_value_to_micro(&val);

	return 0;
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	generic_emul_reset(cold_junction, true);
	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, 0);
}

ZTEST(thermocouple, test_ready)
{
	ARRAY_FOR_EACH_PTR(thermocouples, tc) {
		zassert_true(device_is_ready(tc->dev), "type %c", tc->letter);
	}

	zassert_true(device_is_ready(type_k_die.dev));
}

/* Cold junction at 0 degrees Celsius: the voltage is the one of the table */
ZTEST(thermocouple, test_types)
{
	ARRAY_FOR_EACH_PTR(thermocouples, tc) {
		int16_t raw = RAW_FROM_MICROVOLTS(tc->microvolts);
		int64_t micro;

		set_raw(tc, raw);

		zassert_ok(fetch_micro(tc, SENSOR_CHAN_VOLTAGE, &micro), "type %c", tc->letter);
		zassert_within(micro, NANOVOLTS_FROM_RAW(raw) / 1000, 1, "type %c: %lld uV",
			       tc->letter, micro);

		zassert_ok(fetch_micro(tc, SENSOR_CHAN_AMBIENT_TEMP, &micro), "type %c",
			   tc->letter);
		zassert_within(micro, (int64_t)tc->celsius * 1000000,
			       TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "type %c: %lld udegC",
			       tc->letter, micro);
	}
}

/* Type K: 1.000 mV at 25 degrees Celsius, 4.096 mV at 100 degrees Celsius */
ZTEST(thermocouple, test_cold_junction_compensation)
{
	int64_t micro;

	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, 25);

	/* No voltage: the measuring junction has the temperature of the cold junction */
	set_raw(&type_k, 0);
	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_AMBIENT_TEMP, &micro));
	zassert_within(micro, 25000000, TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "%lld udegC", micro);

	set_raw(&type_k, RAW_FROM_MICROVOLTS(4096 - 1000));
	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_AMBIENT_TEMP, &micro));
	zassert_within(micro, 100000000, TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "%lld udegC", micro);

	/* The measuring junction is colder than the cold junction */
	set_raw(&type_k, RAW_FROM_MICROVOLTS(-1000));
	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_VOLTAGE, &micro));
	zassert_equal(micro, -1000, "%lld uV", micro);
	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_AMBIENT_TEMP, &micro));
	zassert_within(micro, 0, TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "%lld udegC", micro);

	/* A cold junction below 0 degrees Celsius */
	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, -50);
	set_raw(&type_k, RAW_FROM_MICROVOLTS(4096 + 1889));
	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_AMBIENT_TEMP, &micro));
	zassert_within(micro, 100000000, TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "%lld udegC", micro);
}

ZTEST(thermocouple, test_cold_junction_channel)
{
	int64_t micro;

	/* The ambient temperature channel must not be used */
	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, 0);
	set_cold_junction(SENSOR_CHAN_DIE_TEMP, 25);

	set_raw(&type_k_die, RAW_FROM_MICROVOLTS(4096 - 1000));
	zassert_ok(fetch_micro(&type_k_die, SENSOR_CHAN_AMBIENT_TEMP, &micro));
	zassert_within(micro, 100000000, TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "%lld udegC", micro);
}

ZTEST(thermocouple, test_cold_junction_errors)
{
	int64_t micro;

	set_raw(&type_k, 0);

	generic_emul_func_rc(cold_junction, 0, 0, -EIO);
	zassert_equal(sensor_sample_fetch(type_k.dev), -EIO);

	/* The sensor has no value for the channel */
	generic_emul_reset(cold_junction, true);
	zassert_equal(sensor_sample_fetch(type_k.dev), -ENOTSUP);

	/* The reference function of type B starts at 0 degrees Celsius */
	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, -10);
	set_raw(&type_b, RAW_FROM_MICROVOLTS(4834));
	zassert_ok(fetch_micro(&type_b, SENSOR_CHAN_VOLTAGE, &micro));
	zassert_equal(fetch_micro(&type_b, SENSOR_CHAN_AMBIENT_TEMP, &micro), -ERANGE);
}

ZTEST(thermocouple, test_voltage_out_of_range)
{
	int64_t micro;

	/* Type T ends at 400 degrees Celsius with 20.872 mV */
	set_raw(&type_t, RAW_FROM_MICROVOLTS(20872));
	zassert_ok(fetch_micro(&type_t, SENSOR_CHAN_AMBIENT_TEMP, &micro));
	zassert_within(micro, 400000000, TEMPERATURE_TOLERANCE_MICRO_CELSIUS, "%lld udegC", micro);

	set_raw(&type_t, RAW_FROM_MICROVOLTS(21000));
	zassert_ok(fetch_micro(&type_t, SENSOR_CHAN_VOLTAGE, &micro));
	zassert_equal(fetch_micro(&type_t, SENSOR_CHAN_AMBIENT_TEMP, &micro), -ERANGE);

	/* ... and starts at -200 degrees Celsius with -5.603 mV */
	set_raw(&type_t, RAW_FROM_MICROVOLTS(-5700));
	zassert_equal(fetch_micro(&type_t, SENSOR_CHAN_AMBIENT_TEMP, &micro), -ERANGE);

	/* The inverse function of type B starts at 250 degrees Celsius with 0.291 mV */
	set_raw(&type_b, RAW_FROM_MICROVOLTS(200));
	zassert_equal(fetch_micro(&type_b, SENSOR_CHAN_AMBIENT_TEMP, &micro), -ERANGE);
}

ZTEST(thermocouple, test_unsupported_channel)
{
	struct sensor_value val;

	set_raw(&type_k, 0);
	zassert_equal(sensor_sample_fetch_chan(type_k.dev, SENSOR_CHAN_DIE_TEMP), -ENOTSUP);
	zassert_ok(sensor_sample_fetch_chan(type_k.dev, SENSOR_CHAN_AMBIENT_TEMP));
	zassert_ok(sensor_sample_fetch_chan(type_k.dev, SENSOR_CHAN_VOLTAGE));
	zassert_ok(sensor_sample_fetch(type_k.dev));
	zassert_equal(sensor_channel_get(type_k.dev, SENSOR_CHAN_DIE_TEMP, &val), -ENOTSUP);
}

#ifdef CONFIG_SENSOR_ASYNC_API

SENSOR_DT_READ_IODEV(type_k_iodev, TC_K, {SENSOR_CHAN_AMBIENT_TEMP, 0}, {SENSOR_CHAN_VOLTAGE, 0});
SENSOR_DT_READ_IODEV(type_t_iodev, TC_T, {SENSOR_CHAN_ALL, 0});
SENSOR_DT_READ_IODEV(unsupported_iodev, TC_K, {SENSOR_CHAN_DIE_TEMP, 0});

/*
 * The completion of a read can arrive before the work queue releases the
 * submission entry, so back-to-back reads need a second entry.
 */
RTIO_DEFINE(thermocouple_rtio, 2, 2);

static int decode(const struct device *dev, const uint8_t *buf, enum sensor_channel chan,
		  struct sensor_q31_data *data)
{
	const struct sensor_decoder_api *decoder;
	struct sensor_chan_spec chan_spec = {chan, 0};
	uint32_t fit = 0;
	int ret;

	zassert_ok(sensor_get_decoder(dev, &decoder));

	ret = decoder->decode(buf, chan_spec, &fit, 1, data);
	if (ret < 0) {
		return ret;
	}

	zassert_equal(ret, 1);
	zassert_equal(fit, 1);
	zassert_equal(data->header.reading_count, 1);

	/* A buffer holds a single frame */
	zassert_equal(decoder->decode(buf, chan_spec, &fit, 1, data), 0);

	return 0;
}

static int decode_micro(const struct device *dev, const uint8_t *buf, enum sensor_channel chan,
			int64_t *micro)
{
	struct sensor_q31_data data;
	int ret;

	ret = decode(dev, buf, chan, &data);
	if (ret != 0) {
		return ret;
	}

	*micro = (int64_t)data.readings[0].value * 1000000 / (int64_t)BIT64(31 - data.shift);

	return 0;
}

ZTEST(thermocouple, test_read_decode_matches_fetch_get)
{
	uint8_t buf[64];
	int64_t fetched;
	int64_t decoded;

	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, 25);
	set_raw(&type_k, RAW_FROM_MICROVOLTS(4096 - 1000));

	zassert_ok(sensor_read(&type_k_iodev, &thermocouple_rtio, buf, sizeof(buf)));

	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_AMBIENT_TEMP, &fetched));
	zassert_ok(decode_micro(type_k.dev, buf, SENSOR_CHAN_AMBIENT_TEMP, &decoded));
	zassert_within(decoded, fetched, 1, "decoded %lld, fetched %lld", decoded, fetched);
	zassert_within(decoded, 100000000, TEMPERATURE_TOLERANCE_MICRO_CELSIUS);

	zassert_ok(fetch_micro(&type_k, SENSOR_CHAN_VOLTAGE, &fetched));
	zassert_ok(decode_micro(type_k.dev, buf, SENSOR_CHAN_VOLTAGE, &decoded));
	zassert_within(decoded, fetched, 1, "decoded %lld, fetched %lld", decoded, fetched);
}

ZTEST(thermocouple, test_read_decode_shift)
{
	struct sensor_q31_data data;
	uint8_t buf[64];

	/* -1 mV exactly, which is 0 degrees Celsius with the cold junction at 25 */
	set_cold_junction(SENSOR_CHAN_AMBIENT_TEMP, 25);
	set_raw(&type_k, -1024);
	zassert_ok(sensor_read(&type_k_iodev, &thermocouple_rtio, buf, sizeof(buf)));

	/* Volts in the range of 125 mV */
	zassert_ok(decode(type_k.dev, buf, SENSOR_CHAN_VOLTAGE, &data));
	zassert_equal(data.shift, -3);
	zassert_within(data.readings[0].voltage, -(int64_t)BIT64(31 + 3) / 1000, 1);

	/* Degrees Celsius in the range of 2048 */
	zassert_ok(decode(type_k.dev, buf, SENSOR_CHAN_AMBIENT_TEMP, &data));
	zassert_equal(data.shift, 11);
	zassert_within(data.readings[0].temperature, 0,
		       TEMPERATURE_TOLERANCE_MICRO_CELSIUS * (int64_t)BIT(31 - 11) / 1000000);
}

ZTEST(thermocouple, test_read_decode_out_of_range)
{
	uint8_t buf[64];
	int64_t micro;

	/* The read succeeds, decoding the temperature reports the range */
	set_raw(&type_t, RAW_FROM_MICROVOLTS(21000));
	zassert_ok(sensor_read(&type_t_iodev, &thermocouple_rtio, buf, sizeof(buf)));
	zassert_ok(decode_micro(type_t.dev, buf, SENSOR_CHAN_VOLTAGE, &micro));
	zassert_within(micro, 21000, 1, "%lld uV", micro);
	zassert_equal(decode_micro(type_t.dev, buf, SENSOR_CHAN_AMBIENT_TEMP, &micro), -ERANGE);
}

ZTEST(thermocouple, test_read_errors)
{
	uint8_t buf[64];

	set_raw(&type_k, 0);

	zassert_equal(sensor_read(&unsupported_iodev, &thermocouple_rtio, buf, sizeof(buf)),
		      -ENOTSUP);

	generic_emul_func_rc(cold_junction, 0, 0, -EIO);
	zassert_equal(sensor_read(&type_k_iodev, &thermocouple_rtio, buf, sizeof(buf)), -EIO);
}

ZTEST(thermocouple, test_decoder_channels)
{
	const struct sensor_decoder_api *decoder;
	struct sensor_chan_spec temp = {SENSOR_CHAN_AMBIENT_TEMP, 0};
	struct sensor_chan_spec voltage = {SENSOR_CHAN_VOLTAGE, 0};
	struct sensor_chan_spec die_temp = {SENSOR_CHAN_DIE_TEMP, 0};
	struct sensor_chan_spec second_temp = {SENSOR_CHAN_AMBIENT_TEMP, 1};
	uint8_t buf[64] = {0};
	uint16_t frame_count;
	size_t base_size;
	size_t frame_size;

	zassert_ok(sensor_get_decoder(type_k.dev, &decoder));

	zassert_ok(decoder->get_frame_count(buf, temp, &frame_count));
	zassert_equal(frame_count, 1);
	zassert_ok(decoder->get_frame_count(buf, voltage, &frame_count));
	zassert_equal(frame_count, 1);
	zassert_equal(decoder->get_frame_count(buf, die_temp, &frame_count), -ENOTSUP);
	zassert_equal(decoder->get_frame_count(buf, second_temp, &frame_count), -ENOTSUP);

	zassert_ok(decoder->get_size_info(temp, &base_size, &frame_size));
	zassert_equal(base_size, sizeof(struct sensor_q31_data));
	zassert_equal(frame_size, sizeof(struct sensor_q31_sample_data));
	zassert_equal(decoder->get_size_info(die_temp, &base_size, &frame_size), -ENOTSUP);
}

#endif /* CONFIG_SENSOR_ASYNC_API */

ZTEST_SUITE(thermocouple, NULL, NULL, before, NULL, NULL);
