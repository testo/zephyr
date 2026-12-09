/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define FAKE_MAX_FRAMES 4

/* Encoded buffer of the fake decoder: one status word per frame */
struct fake_buffer {
	uint16_t frame_count;
	/* Frame at which get_status fails with -EINVAL, or a negative value for none */
	int fail_at;
	uint32_t status[FAKE_MAX_FRAMES];
};

static const struct sensor_chan_spec fake_chan = {
	.chan_type = SENSOR_CHAN_AMBIENT_TEMP,
	.chan_idx = 0,
};

static int fake_get_status(const uint8_t *buffer, struct sensor_chan_spec chan_spec, uint32_t *fit,
			   uint16_t max_count, uint32_t *status_out)
{
	const struct fake_buffer *fake = (const struct fake_buffer *)buffer;
	int count = 0;

	if (!sensor_chan_spec_eq(chan_spec, fake_chan)) {
		return -EINVAL;
	}

	while ((count < max_count) && (*fit < fake->frame_count)) {
		if ((fake->fail_at >= 0) && (*fit == (uint32_t)fake->fail_at)) {
			return -EINVAL;
		}
		status_out[count] = fake->status[*fit];
		(*fit)++;
		count++;
	}

	return count;
}

static const struct sensor_decoder_api fake_decoder = {
	.get_status = fake_get_status,
};

/* A decoder of a sensor that does not report any measurement status */
static const struct sensor_decoder_api no_status_decoder;

ZTEST(sensor_decoder_status, test_no_status_op)
{
	const struct fake_buffer fake = {.frame_count = 1, .fail_at = -1};
	uint32_t status = UINT32_MAX;
	uint32_t fit = 0;

	zassert_equal(sensor_decoder_get_status(&no_status_decoder, (const uint8_t *)&fake,
						fake_chan, &fit, 1, &status),
		      -ENOTSUP);
	zassert_equal(fit, 0, "iterator must not advance");

	zassert_equal(sensor_decoder_get_buffer_status(&no_status_decoder, (const uint8_t *)&fake,
						       fake_chan, &status),
		      -ENOTSUP);
	zassert_equal(status, UINT32_MAX, "status must not be written on error");
}

ZTEST(sensor_decoder_status, test_get_status_iterates_frames)
{
	const struct fake_buffer fake = {
		.frame_count = 3,
		.fail_at = -1,
		.status = {SENSOR_STATUS_OK, SENSOR_STATUS_OVERRANGE,
			   SENSOR_STATUS_FAULT | SENSOR_STATUS_INVALID},
	};
	uint32_t status[FAKE_MAX_FRAMES];
	uint32_t fit = 0;

	zassert_equal(sensor_decoder_get_status(&fake_decoder, (const uint8_t *)&fake, fake_chan,
						&fit, 2, status),
		      2);
	zassert_equal(fit, 2);
	zassert_equal(status[0], SENSOR_STATUS_OK);
	zassert_equal(status[1], SENSOR_STATUS_OVERRANGE);

	zassert_equal(sensor_decoder_get_status(&fake_decoder, (const uint8_t *)&fake, fake_chan,
						&fit, 2, status),
		      1);
	zassert_equal(fit, 3);
	zassert_equal(status[0], SENSOR_STATUS_FAULT | SENSOR_STATUS_INVALID);

	zassert_equal(sensor_decoder_get_status(&fake_decoder, (const uint8_t *)&fake, fake_chan,
						&fit, 2, status),
		      0, "no frames are left");
}

ZTEST(sensor_decoder_status, test_buffer_status_combines_frames)
{
	const struct fake_buffer fake = {
		.frame_count = 4,
		.fail_at = -1,
		.status = {SENSOR_STATUS_OK, SENSOR_STATUS_OVERRANGE, SENSOR_STATUS_OK,
			   SENSOR_STATUS_UNDERRANGE | SENSOR_STATUS_PRIV_START},
	};
	uint32_t status = UINT32_MAX;

	zassert_ok(sensor_decoder_get_buffer_status(&fake_decoder, (const uint8_t *)&fake,
						    fake_chan, &status));
	zassert_equal(status, SENSOR_STATUS_OVERRANGE | SENSOR_STATUS_UNDERRANGE |
				      SENSOR_STATUS_PRIV_START);
}

ZTEST(sensor_decoder_status, test_buffer_status_ok)
{
	const struct fake_buffer fake = {.frame_count = 2, .fail_at = -1};
	uint32_t status = UINT32_MAX;

	zassert_ok(sensor_decoder_get_buffer_status(&fake_decoder, (const uint8_t *)&fake,
						    fake_chan, &status));
	zassert_equal(status, SENSOR_STATUS_OK);
}

ZTEST(sensor_decoder_status, test_buffer_status_no_frames)
{
	const struct fake_buffer fake = {.frame_count = 0, .fail_at = -1};
	uint32_t status = UINT32_MAX;

	zassert_ok(sensor_decoder_get_buffer_status(&fake_decoder, (const uint8_t *)&fake,
						    fake_chan, &status));
	zassert_equal(status, SENSOR_STATUS_OK);
}

ZTEST(sensor_decoder_status, test_buffer_status_propagates_errors)
{
	const struct fake_buffer fake = {
		.frame_count = 3,
		.fail_at = 1,
		.status = {SENSOR_STATUS_OVERRANGE},
	};
	const struct sensor_chan_spec other_chan = {
		.chan_type = SENSOR_CHAN_HUMIDITY,
		.chan_idx = 0,
	};
	uint32_t status = UINT32_MAX;

	zassert_equal(sensor_decoder_get_buffer_status(&fake_decoder, (const uint8_t *)&fake,
						       fake_chan, &status),
		      -EINVAL, "an error on a later frame must be reported");
	zassert_equal(status, UINT32_MAX, "status must not be written on error");

	zassert_equal(sensor_decoder_get_buffer_status(&fake_decoder, (const uint8_t *)&fake,
						       other_chan, &status),
		      -EINVAL);
	zassert_equal(status, UINT32_MAX, "status must not be written on error");
}

ZTEST_SUITE(sensor_decoder_status, NULL, NULL, NULL, NULL, NULL);
