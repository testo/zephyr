/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "thermocouple.h"

LOG_MODULE_REGISTER(thermocouple, CONFIG_SENSOR_LOG_LEVEL);

/*
 * Like adc_raw_to_microvolts(), but in nanovolts: one microvolt is 0.2 K for
 * the types R and S.
 */
static int thermocouple_raw_to_nanovolts(int32_t ref_mv, enum adc_gain gain, uint8_t resolution,
					 int32_t *valp)
{
	/* Microvolts, scaled by 2^resolution */
	int64_t scaled_uv = (int64_t)*valp * ref_mv * 1000;
	int64_t uv;
	int64_t nv;
	int ret;

	ret = adc_gain_invert_64(gain, &scaled_uv);
	if (ret != 0) {
		return ret;
	}

	/* Split, the product with 1000 could overflow for the whole value */
	uv = scaled_uv >> resolution;
	if ((uv > (INT32_MAX / 1000 - 1)) || (uv < (INT32_MIN / 1000 + 1))) {
		return -ERANGE;
	}

	nv = uv * 1000 + (((scaled_uv - uv * (int64_t)BIT64(resolution)) * 1000) >> resolution);
	*valp = (int32_t)nv;

	return 0;
}

static int thermocouple_read_voltage(const struct device *dev, int32_t *voltage_nv)
{
	const struct thermocouple_config *config = dev->config;
	const struct adc_dt_spec *port = &config->port;
	struct adc_sequence sequence = {0};
	union {
		int16_t s16;
		int32_t s32;
	} buf;
	int32_t val;
	int ret;

	/* The ADC channel may be shared with other users, set it up every time */
	ret = adc_channel_setup_dt(port);
	if (ret != 0) {
		LOG_ERR("ADC channel setup failed: %d", ret);
		return ret;
	}

	ret = adc_sequence_init_dt(port, &sequence);
	if (ret != 0) {
		LOG_ERR("ADC sequence init failed: %d", ret);
		return ret;
	}

	sequence.buffer = &buf;
	sequence.buffer_size = sizeof(buf);

	ret = adc_read_dt(port, &sequence);
	if (ret != 0) {
		LOG_ERR("ADC read failed: %d", ret);
		return ret;
	}

	if (port->resolution > 16U) {
		val = buf.s32;
	} else if (port->channel_cfg.differential) {
		val = buf.s16;
	} else {
		val = (uint16_t)buf.s16;
	}

	ret = adc_raw_to_x_dt_chan(thermocouple_raw_to_nanovolts, port, &port->channel_cfg, &val);
	if (ret != 0) {
		LOG_DBG("no voltage for the ADC sample: %d", ret);
		return ret;
	}

	*voltage_nv = val;

	return 0;
}

static int thermocouple_read_cold_junction(const struct device *dev, int32_t *ucelsius)
{
	const struct thermocouple_config *config = dev->config;
	struct sensor_value val;
	int64_t micro;
	int ret;

	ret = sensor_sample_fetch(config->cold_junction);
	if (ret != 0) {
		LOG_ERR("cold junction sensor fetch failed: %d", ret);
		return ret;
	}

	ret = sensor_channel_get(config->cold_junction, config->cold_junction_chan, &val);
	if (ret != 0) {
		LOG_ERR("cold junction sensor has no temperature: %d", ret);
		return ret;
	}

	micro = sensor_value_to_micro(&val);
	if ((micro > INT32_MAX) || (micro < INT32_MIN)) {
		return -ERANGE;
	}

	*ucelsius = (int32_t)micro;

	return 0;
}

int thermocouple_measure(const struct device *dev, struct thermocouple_sample *sample)
{
	int ret;

	ret = thermocouple_read_voltage(dev, &sample->voltage_nv);
	if (ret != 0) {
		return ret;
	}

	return thermocouple_read_cold_junction(dev, &sample->cold_junction_ucelsius);
}

int thermocouple_voltage(const struct thermocouple_sample *sample, q31_t *voltage)
{
	if ((sample->voltage_nv > THERMOCOUPLE_VOLTAGE_MAX_NV) ||
	    (sample->voltage_nv < -THERMOCOUPLE_VOLTAGE_MAX_NV)) {
		return -ERANGE;
	}

	/* Volts as Q31 value: nanovolts * 2^(31 - shift) / 10^9 */
	*voltage = (q31_t)(((int64_t)sample->voltage_nv *
			    (int64_t)BIT64(31 - THERMOCOUPLE_VOLTAGE_SHIFT)) /
			   1000000000);

	return 0;
}

int thermocouple_temperature(enum thermocouple_type type, const struct thermocouple_sample *sample,
			     int64_t *micro_celsius)
{
	double cold_junction_mv;
	double celsius;
	int ret;

	ret = thermocouple_its90_voltage(type, sample->cold_junction_ucelsius / 1000000.0,
					 &cold_junction_mv);
	if (ret != 0) {
		return ret;
	}

	ret = thermocouple_its90_temperature(
		type, sample->voltage_nv / 1000000.0 + cold_junction_mv, &celsius);
	if (ret != 0) {
		return ret;
	}

	*micro_celsius = (int64_t)(celsius * 1000000.0);

	return 0;
}

static bool thermocouple_chan_supported(enum sensor_channel chan)
{
	return (chan == SENSOR_CHAN_AMBIENT_TEMP) || (chan == SENSOR_CHAN_VOLTAGE);
}

static int thermocouple_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct thermocouple_data *data = dev->data;

	if ((chan != SENSOR_CHAN_ALL) && !thermocouple_chan_supported(chan)) {
		return -ENOTSUP;
	}

	return thermocouple_measure(dev, &data->sample);
}

static int thermocouple_channel_get(const struct device *dev, enum sensor_channel chan,
				    struct sensor_value *val)
{
	const struct thermocouple_config *config = dev->config;
	struct thermocouple_data *data = dev->data;
	int64_t micro;
	int ret;

	if (!thermocouple_chan_supported(chan)) {
		return -ENOTSUP;
	}

	if (chan == SENSOR_CHAN_VOLTAGE) {
		micro = data->sample.voltage_nv / 1000;
	} else {
		ret = thermocouple_temperature(config->type, &data->sample, &micro);
		if (ret != 0) {
			return ret;
		}
	}

	return sensor_value_from_micro(val, micro);
}

static DEVICE_API(sensor, thermocouple_api) = {
	.sample_fetch = thermocouple_sample_fetch,
	.channel_get = thermocouple_channel_get,
#ifdef CONFIG_SENSOR_ASYNC_API
	.submit = thermocouple_submit,
	.get_decoder = thermocouple_get_decoder,
#endif
};

static int thermocouple_init(const struct device *dev)
{
	const struct thermocouple_config *config = dev->config;
	const struct adc_dt_spec *port = &config->port;
	int ret;

	if (!adc_is_ready_dt(port)) {
		LOG_ERR_DEVICE_NOT_READY(port->dev);
		return -ENODEV;
	}

	if (!device_is_ready(config->cold_junction)) {
		LOG_ERR_DEVICE_NOT_READY(config->cold_junction);
		return -ENODEV;
	}

	if (!port->channel_cfg_dt_node_exists) {
		LOG_ERR("ADC channel %u has no devicetree node", port->channel_id);
		return -EINVAL;
	}

	ret = adc_channel_setup_dt(port);
	if (ret != 0) {
		LOG_ERR("ADC channel setup failed: %d", ret);
		return ret;
	}

	return 0;
}

#define THERMOCOUPLE_COLD_JUNCTION_CHAN(inst)                                                      \
	(DT_INST_ENUM_HAS_VALUE(inst, cold_junction_channel, die_temp) ? SENSOR_CHAN_DIE_TEMP      \
								       : SENSOR_CHAN_AMBIENT_TEMP)

#define THERMOCOUPLE_INIT(inst)                                                                    \
	static struct thermocouple_data thermocouple_data_##inst;                                  \
                                                                                                   \
	static const struct thermocouple_config thermocouple_config_##inst = {                     \
		.port = ADC_DT_SPEC_INST_GET(inst),                                                \
		.cold_junction = DEVICE_DT_GET(DT_INST_PHANDLE(inst, cold_junction_sensor)),       \
		.cold_junction_chan = THERMOCOUPLE_COLD_JUNCTION_CHAN(inst),                       \
		.type = (enum thermocouple_type)DT_INST_ENUM_IDX(inst, thermocouple_type),         \
	};                                                                                         \
                                                                                                   \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, thermocouple_init, NULL, &thermocouple_data_##inst,     \
				     &thermocouple_config_##inst, POST_KERNEL,                     \
				     CONFIG_SENSOR_INIT_PRIORITY, &thermocouple_api);

DT_INST_FOREACH_STATUS_OKAY(THERMOCOUPLE_INIT)
