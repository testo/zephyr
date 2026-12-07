/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/rtio/work.h>

#include "max31865.h"

LOG_MODULE_DECLARE(MAX31865, CONFIG_SENSOR_LOG_LEVEL);

static bool max31865_chan_supported(struct sensor_chan_spec chan_spec)
{
	return chan_spec.chan_idx == 0 && (chan_spec.chan_type == SENSOR_CHAN_AMBIENT_TEMP ||
					   chan_spec.chan_type == SENSOR_CHAN_ALL);
}

static void max31865_submit_sync(struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *read_cfg = iodev_sqe->sqe.iodev->data;
	const struct device *dev = read_cfg->sensor;
	const struct max31865_config *config = dev->config;
	struct max31865_encoded_data *edata;
	uint8_t *buf;
	uint32_t buf_len;
	uint64_t cycles;
	uint16_t rtd;
	int err;

	err = rtio_sqe_rx_buf(iodev_sqe, sizeof(*edata), sizeof(*edata), &buf, &buf_len);
	if (err != 0) {
		rtio_iodev_sqe_err(iodev_sqe, err);
		return;
	}

	/* Blocks for the conversion time, which is why this runs on the RTIO work queue */
	err = max31865_read_rtd(dev, &rtd);
	if (err < 0) {
		rtio_iodev_sqe_err(iodev_sqe, err);
		return;
	}

	err = sensor_clock_get_cycles(&cycles);
	if (err < 0) {
		rtio_iodev_sqe_err(iodev_sqe, err);
		return;
	}

	edata = (struct max31865_encoded_data *)buf;
	edata->timestamp = sensor_clock_cycles_to_ns(cycles);
	edata->rtd = rtd;
	edata->resistance_reference = config->resistance_reference;
	edata->resistance_at_zero = config->resistance_at_zero;

	rtio_iodev_sqe_ok(iodev_sqe, 0);
}

void max31865_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *read_cfg = iodev_sqe->sqe.iodev->data;
	struct rtio_work_req *req;

	ARG_UNUSED(dev);

	if (read_cfg->is_streaming) {
		rtio_iodev_sqe_err(iodev_sqe, -ENOTSUP);
		return;
	}

	for (size_t i = 0; i < read_cfg->count; i++) {
		if (!max31865_chan_supported(read_cfg->channels[i])) {
			rtio_iodev_sqe_err(iodev_sqe, -ENOTSUP);
			return;
		}
	}

	req = rtio_work_req_alloc();
	if (req == NULL) {
		LOG_ERR("RTIO work item allocation failed, consider increasing "
			"CONFIG_RTIO_WORKQ_POOL_ITEMS");
		rtio_iodev_sqe_err(iodev_sqe, -ENOMEM);
		return;
	}

	rtio_work_req_submit(req, iodev_sqe, max31865_submit_sync);
}

static int max31865_decoder_get_frame_count(const uint8_t *buffer,
					    struct sensor_chan_spec chan_spec,
					    uint16_t *frame_count)
{
	ARG_UNUSED(buffer);

	if (chan_spec.chan_type != SENSOR_CHAN_AMBIENT_TEMP || chan_spec.chan_idx != 0) {
		return -ENOTSUP;
	}

	*frame_count = 1;
	return 0;
}

static int max31865_decoder_get_size_info(struct sensor_chan_spec chan_spec, size_t *base_size,
					  size_t *frame_size)
{
	if (chan_spec.chan_type != SENSOR_CHAN_AMBIENT_TEMP || chan_spec.chan_idx != 0) {
		return -ENOTSUP;
	}

	*base_size = sizeof(struct sensor_q31_data);
	*frame_size = sizeof(struct sensor_q31_sample_data);
	return 0;
}

static int max31865_decoder_decode(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
				   uint32_t *fit, uint16_t max_count, void *data_out)
{
	const struct max31865_encoded_data *edata = (const struct max31865_encoded_data *)buffer;
	struct sensor_q31_data *out = data_out;
	const double limit = (double)BIT(MAX31865_TEMP_SHIFT);
	double temperature;
	int64_t q;

	/* A buffer holds a single frame */
	if (*fit != 0) {
		return 0;
	}

	if (max_count == 0 || chan_spec.chan_type != SENSOR_CHAN_AMBIENT_TEMP ||
	    chan_spec.chan_idx != 0) {
		return -EINVAL;
	}

	temperature = max31865_rtd_to_temperature(edata->rtd, edata->resistance_reference,
						  edata->resistance_at_zero);
	/* NaN compares unequal to itself; the minimal C library has no isnan() */
	if (temperature != temperature) {
		return -ERANGE;
	}

	/* q31 = temperature / 2^shift * 2^31, saturated to the q31 range */
	temperature = CLAMP(temperature, -limit, limit);
	q = (int64_t)(temperature * (double)BIT64(31 - MAX31865_TEMP_SHIFT));

	out->header.base_timestamp_ns = edata->timestamp;
	out->header.reading_count = 1;
	out->shift = MAX31865_TEMP_SHIFT;
	out->readings[0].timestamp_delta = 0;
	out->readings[0].temperature = (q31_t)CLAMP(q, INT32_MIN, INT32_MAX);

	*fit = 1;
	return 1;
}

SENSOR_DECODER_API_DT_DEFINE() = {
	.get_frame_count = max31865_decoder_get_frame_count,
	.get_size_info = max31865_decoder_get_size_info,
	.decode = max31865_decoder_decode,
};

int max31865_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder)
{
	ARG_UNUSED(dev);

	*decoder = &SENSOR_DECODER_NAME();
	return 0;
}
