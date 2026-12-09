/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/ztest.h>

#include "ens210.h"
#include "ens210_emul.h"

#define ENS210_NODE DT_NODELABEL(ens210)

/* 50 %RH in units of 1/512 %RH */
#define RAW_HUMIDITY_50_PERCENT 25600U
/* 298.15625 K (25.00625 degrees Celsius) in units of 1/64 K */
#define RAW_TEMP_25_DEGREES     19082U

static const struct device *const dev = DEVICE_DT_GET(ENS210_NODE);
static const struct emul *const emul = EMUL_DT_GET(ENS210_NODE);

static const struct sensor_chan_spec temp_chan = {SENSOR_CHAN_AMBIENT_TEMP, 0};
static const struct sensor_chan_spec humidity_chan = {SENSOR_CHAN_HUMIDITY, 0};

SENSOR_DT_READ_IODEV(ens210_iodev, ENS210_NODE, {SENSOR_CHAN_AMBIENT_TEMP, 0},
		     {SENSOR_CHAN_HUMIDITY, 0});
RTIO_DEFINE(ens210_ctx, 1, 1);

static uint8_t buf[64];

static const struct sensor_decoder_api *get_decoder(void)
{
	const struct sensor_decoder_api *decoder;

	zassert_ok(sensor_get_decoder(dev, &decoder));

	return decoder;
}

static uint32_t get_frame_status(const struct sensor_decoder_api *decoder,
				 struct sensor_chan_spec chan)
{
	uint32_t status = UINT32_MAX;
	uint32_t fit = 0;

	zassert_equal(sensor_decoder_get_status(decoder, buf, chan, &fit, 1, &status), 1);
	zassert_equal(fit, 1);

	return status;
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	zassert_true(device_is_ready(dev));

	/*
	 * The test thread preempts the RTIO work queue as soon as a read completes. Let the work
	 * queue finish the read of the previous test, a read that follows directly would fail
	 * with -ENOMEM.
	 */
	k_sleep(K_MSEC(1));

	ens210_emul_set_value(emul, ENS210_REG_T_VAL, RAW_TEMP_25_DEGREES, true);
	ens210_emul_set_value(emul, ENS210_REG_H_VAL, RAW_HUMIDITY_50_PERCENT, true);
}

ZTEST(ens210, test_valid_conversion_has_status_ok)
{
	const struct sensor_decoder_api *decoder = get_decoder();
	struct sensor_q31_data data;
	uint32_t status = UINT32_MAX;
	uint32_t fit = 0;

	zassert_ok(sensor_read(&ens210_iodev, &ens210_ctx, buf, sizeof(buf)));

	zassert_equal(get_frame_status(decoder, temp_chan), SENSOR_STATUS_OK);
	zassert_equal(get_frame_status(decoder, humidity_chan), SENSOR_STATUS_OK);

	zassert_ok(sensor_decoder_get_buffer_status(decoder, buf, temp_chan, &status));
	zassert_equal(status, SENSOR_STATUS_OK);

	zassert_equal(decoder->decode(buf, humidity_chan, &fit, 1, &data), 1);
	/* 50 %RH as Q31 value */
	zassert_equal(data.readings[0].humidity, 50 << (31 - data.shift));
}

ZTEST(ens210, test_conversion_not_valid_is_reported_as_status)
{
	const struct sensor_decoder_api *decoder = get_decoder();
	struct sensor_q31_data data;
	uint32_t status = UINT32_MAX;
	uint32_t fit = 0;

	ens210_emul_set_value(emul, ENS210_REG_T_VAL, 0, false);

	/* The read succeeds, a conversion that is not valid is no communication error */
	zassert_ok(sensor_read(&ens210_iodev, &ens210_ctx, buf, sizeof(buf)));

	zassert_equal(get_frame_status(decoder, temp_chan),
		      SENSOR_STATUS_NOT_READY | SENSOR_STATUS_INVALID);
	zassert_equal(get_frame_status(decoder, humidity_chan), SENSOR_STATUS_OK,
		      "the status is reported per channel");

	zassert_ok(sensor_decoder_get_buffer_status(decoder, buf, temp_chan, &status));
	zassert_equal(status, SENSOR_STATUS_NOT_READY | SENSOR_STATUS_INVALID);
	zassert_ok(sensor_decoder_get_buffer_status(decoder, buf, humidity_chan, &status));
	zassert_equal(status, SENSOR_STATUS_OK);

	/* The frame is still decoded, the status tells that its value must not be used */
	zassert_equal(decoder->decode(buf, temp_chan, &fit, 1, &data), 1);
}

ZTEST(ens210, test_crc_error_fails_the_read)
{
	ens210_emul_corrupt_crc(emul, ENS210_REG_H_VAL);

	zassert_equal(sensor_read(&ens210_iodev, &ens210_ctx, buf, sizeof(buf)), -EIO);
}

ZTEST(ens210, test_crc_error_of_conversion_not_valid_fails_the_read)
{
	ens210_emul_set_value(emul, ENS210_REG_H_VAL, 0, false);
	ens210_emul_corrupt_crc(emul, ENS210_REG_H_VAL);

	zassert_equal(sensor_read(&ens210_iodev, &ens210_ctx, buf, sizeof(buf)), -EIO);
}

ZTEST(ens210, test_get_status_iterator_and_channels)
{
	const struct sensor_decoder_api *decoder = get_decoder();
	const struct sensor_chan_spec pressure_chan = {SENSOR_CHAN_PRESS, 0};
	const struct sensor_chan_spec second_temp_chan = {SENSOR_CHAN_AMBIENT_TEMP, 1};
	uint32_t status = UINT32_MAX;
	uint32_t fit = 0;

	zassert_ok(sensor_read(&ens210_iodev, &ens210_ctx, buf, sizeof(buf)));

	zassert_equal(sensor_decoder_get_status(decoder, buf, temp_chan, &fit, 0, &status), 0);
	zassert_equal(fit, 0);

	zassert_equal(sensor_decoder_get_status(decoder, buf, temp_chan, &fit, 4, &status), 1,
		      "the buffer holds a single frame");
	zassert_equal(sensor_decoder_get_status(decoder, buf, temp_chan, &fit, 4, &status), 0,
		      "no frames are left");

	fit = 0;
	zassert_equal(sensor_decoder_get_status(decoder, buf, pressure_chan, &fit, 1, &status),
		      -EINVAL);
	zassert_equal(sensor_decoder_get_status(decoder, buf, second_temp_chan, &fit, 1, &status),
		      -EINVAL);
}

ZTEST(ens210, test_fetch_and_get_is_unchanged)
{
	struct sensor_value val;

	zassert_ok(sensor_sample_fetch(dev));
	zassert_ok(sensor_channel_get(dev, SENSOR_CHAN_AMBIENT_TEMP, &val));
	zassert_equal(val.val1, 25);
	zassert_equal(val.val2, 6250);
	zassert_ok(sensor_channel_get(dev, SENSOR_CHAN_HUMIDITY, &val));
	zassert_equal(val.val1, 50);
	zassert_equal(val.val2, 0);

	/* Fetch and get has no way to report a status, the fetch keeps failing */
	ens210_emul_set_value(emul, ENS210_REG_T_VAL, 0, false);
	zassert_equal(sensor_sample_fetch(dev), -EIO);
}

ZTEST_SUITE(ens210, NULL, NULL, before, NULL, NULL);
