/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/logging/log.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/rtio/work.h>
#include <zephyr/sys/util.h>

#include "thermocouple.h"

LOG_MODULE_DECLARE(thermocouple, CONFIG_SENSOR_LOG_LEVEL);

static bool thermocouple_chan_supported(struct sensor_chan_spec chan_spec)
{
	return (chan_spec.chan_idx == 0) && ((chan_spec.chan_type == SENSOR_CHAN_AMBIENT_TEMP) ||
					     (chan_spec.chan_type == SENSOR_CHAN_VOLTAGE));
}

static void thermocouple_submit_sync(struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *read_cfg = iodev_sqe->sqe.iodev->data;
	const struct device *dev = read_cfg->sensor;
	const struct thermocouple_config *config = dev->config;
	struct thermocouple_encoded_data *edata;
	struct thermocouple_sample sample;
	uint8_t *buf;
	uint32_t buf_len;
	uint64_t cycles;
	int ret;

	ret = rtio_sqe_rx_buf(iodev_sqe, sizeof(*edata), sizeof(*edata), &buf, &buf_len);
	if (ret != 0) {
		rtio_iodev_sqe_err(iodev_sqe, ret);
		return;
	}

	/*
	 * Blocks for the ADC conversion and for the cold junction sensor, which is why this
	 * runs on the RTIO work queue.
	 */
	ret = thermocouple_measure(dev, &sample);
	if (ret != 0) {
		rtio_iodev_sqe_err(iodev_sqe, ret);
		return;
	}

	ret = sensor_clock_get_cycles(&cycles);
	if (ret != 0) {
		rtio_iodev_sqe_err(iodev_sqe, ret);
		return;
	}

	edata = (struct thermocouple_encoded_data *)buf;
	edata->timestamp = sensor_clock_cycles_to_ns(cycles);
	edata->sample = sample;
	edata->type = (uint8_t)config->type;

	rtio_iodev_sqe_ok(iodev_sqe, 0);
}

void thermocouple_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *read_cfg = iodev_sqe->sqe.iodev->data;
	struct rtio_work_req *req;

	ARG_UNUSED(dev);

	if (read_cfg->is_streaming) {
		rtio_iodev_sqe_err(iodev_sqe, -ENOTSUP);
		return;
	}

	for (size_t i = 0; i < read_cfg->count; i++) {
		struct sensor_chan_spec chan_spec = read_cfg->channels[i];

		if (!thermocouple_chan_supported(chan_spec) &&
		    !((chan_spec.chan_type == SENSOR_CHAN_ALL) && (chan_spec.chan_idx == 0))) {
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

	rtio_work_req_submit(req, iodev_sqe, thermocouple_submit_sync);
}

static int thermocouple_decoder_get_frame_count(const uint8_t *buffer,
						struct sensor_chan_spec chan_spec,
						uint16_t *frame_count)
{
	ARG_UNUSED(buffer);

	if (!thermocouple_chan_supported(chan_spec)) {
		return -ENOTSUP;
	}

	*frame_count = 1;

	return 0;
}

static int thermocouple_decoder_get_size_info(struct sensor_chan_spec chan_spec, size_t *base_size,
					      size_t *frame_size)
{
	if (!thermocouple_chan_supported(chan_spec)) {
		return -ENOTSUP;
	}

	*base_size = sizeof(struct sensor_q31_data);
	*frame_size = sizeof(struct sensor_q31_sample_data);

	return 0;
}

static int thermocouple_decoder_decode(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
				       uint32_t *fit, uint16_t max_count, void *data_out)
{
	const struct thermocouple_encoded_data *edata =
		(const struct thermocouple_encoded_data *)buffer;
	struct sensor_q31_data *out = data_out;
	int64_t micro_celsius;
	q31_t value;
	int ret;

	/* A buffer holds a single frame */
	if (*fit != 0) {
		return 0;
	}

	if ((max_count == 0) || !thermocouple_chan_supported(chan_spec)) {
		return -EINVAL;
	}

	if (chan_spec.chan_type == SENSOR_CHAN_VOLTAGE) {
		ret = thermocouple_voltage(&edata->sample, &value);
		if (ret != 0) {
			return ret;
		}

		out->shift = THERMOCOUPLE_VOLTAGE_SHIFT;
	} else {
		ret = thermocouple_temperature((enum thermocouple_type)edata->type, &edata->sample,
					       &micro_celsius);
		if (ret != 0) {
			return ret;
		}

		/* The types end at 1820 degrees Celsius, which fits the shift */
		value = (q31_t)((micro_celsius *
				 (int64_t)BIT64(31 - THERMOCOUPLE_TEMPERATURE_SHIFT)) /
				1000000);
		out->shift = THERMOCOUPLE_TEMPERATURE_SHIFT;
	}

	out->header.base_timestamp_ns = edata->timestamp;
	out->header.reading_count = 1;
	out->readings[0].timestamp_delta = 0;
	out->readings[0].value = value;

	*fit = 1;

	return 1;
}

SENSOR_DECODER_API_DT_DEFINE() = {
	.get_frame_count = thermocouple_decoder_get_frame_count,
	.get_size_info = thermocouple_decoder_get_size_info,
	.decode = thermocouple_decoder_decode,
};

int thermocouple_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder)
{
	ARG_UNUSED(dev);

	*decoder = &SENSOR_DECODER_NAME();

	return 0;
}
