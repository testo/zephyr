/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_THERMOCOUPLE_THERMOCOUPLE_H_
#define ZEPHYR_DRIVERS_SENSOR_THERMOCOUPLE_THERMOCOUPLE_H_

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/dsp/types.h>

#include "thermocouple_its90.h"

#define DT_DRV_COMPAT zephyr_thermocouple

/* The coefficients of a type are only built if an instance uses the type */
#define THERMOCOUPLE_INST_HAS_TYPE(inst, type)                                                     \
	DT_INST_ENUM_HAS_VALUE(inst, thermocouple_type, type) ||
#define THERMOCOUPLE_ANY_INST_HAS_TYPE(type)                                                       \
	(DT_INST_FOREACH_STATUS_OKAY_VARGS(THERMOCOUPLE_INST_HAS_TYPE, type) 0)

/* Shift of the temperature in degrees Celsius: up to 2048 degrees Celsius */
#define THERMOCOUPLE_TEMPERATURE_SHIFT 11
/* Shift of the voltage in volts: up to 125 mV, the types reach from -10 mV to 77 mV */
#define THERMOCOUPLE_VOLTAGE_SHIFT     -3
/* Largest absolute voltage in nanovolts that fits THERMOCOUPLE_VOLTAGE_SHIFT */
#define THERMOCOUPLE_VOLTAGE_MAX_NV    124999999

struct thermocouple_config {
	struct adc_dt_spec port;
	const struct device *cold_junction;
	enum sensor_channel cold_junction_chan;
	enum thermocouple_type type;
};

/* One measurement: all that the conversion needs besides the type */
struct thermocouple_sample {
	/* Thermocouple voltage in nanovolts */
	int32_t voltage_nv;
	/* Cold junction temperature in micro degrees Celsius */
	int32_t cold_junction_ucelsius;
};

struct thermocouple_data {
	/* Sample of sensor_sample_fetch() */
	struct thermocouple_sample sample;
};

/* Encoded sample produced by the read and decode API, the decoder needs no device */
struct thermocouple_encoded_data {
	uint64_t timestamp;
	struct thermocouple_sample sample;
	/* enum thermocouple_type */
	uint8_t type;
};

/* Measure the thermocouple voltage and the cold junction temperature, blocks */
int thermocouple_measure(const struct device *dev, struct thermocouple_sample *sample);

/* Thermocouple voltage in volts with the shift THERMOCOUPLE_VOLTAGE_SHIFT */
int thermocouple_voltage(const struct thermocouple_sample *sample, q31_t *voltage);

/*
 * Cold junction compensated temperature in micro degrees Celsius: -ERANGE if the cold
 * junction temperature or the compensated voltage is outside of the range of the type.
 */
int thermocouple_temperature(enum thermocouple_type type, const struct thermocouple_sample *sample,
			     int64_t *micro_celsius);

#ifdef CONFIG_SENSOR_ASYNC_API
void thermocouple_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe);
int thermocouple_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder);
#endif

#endif /* ZEPHYR_DRIVERS_SENSOR_THERMOCOUPLE_THERMOCOUPLE_H_ */
