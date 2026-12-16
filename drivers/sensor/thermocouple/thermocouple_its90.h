/*
 * Copyright (c) 2026 Testo SE & Co. KGaA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_THERMOCOUPLE_THERMOCOUPLE_ITS90_H_
#define ZEPHYR_DRIVERS_SENSOR_THERMOCOUPLE_THERMOCOUPLE_ITS90_H_

/** Thermocouple types, in the order of the thermocouple-type devicetree property */
enum thermocouple_type {
	THERMOCOUPLE_TYPE_B,
	THERMOCOUPLE_TYPE_E,
	THERMOCOUPLE_TYPE_J,
	THERMOCOUPLE_TYPE_K,
	THERMOCOUPLE_TYPE_N,
	THERMOCOUPLE_TYPE_R,
	THERMOCOUPLE_TYPE_S,
	THERMOCOUPLE_TYPE_T,
	THERMOCOUPLE_TYPE_COUNT,
};

/**
 * @brief Voltage of a thermocouple with its reference junction at 0 degrees Celsius
 *
 * ITS-90 reference function of the type.
 *
 * @param type Thermocouple type
 * @param celsius Temperature of the measuring junction in degrees Celsius
 * @param millivolts Thermocouple voltage in millivolts
 *
 * @retval 0 on success
 * @retval -ERANGE if the temperature is outside of the range of the reference function
 * @retval -ENOTSUP if no devicetree node uses the type, its coefficients are not built then
 */
int thermocouple_its90_voltage(enum thermocouple_type type, double celsius, double *millivolts);

/**
 * @brief Temperature of a thermocouple with its reference junction at 0 degrees Celsius
 *
 * ITS-90 inverse function of the type.
 *
 * @param type Thermocouple type
 * @param millivolts Thermocouple voltage in millivolts
 * @param celsius Temperature of the measuring junction in degrees Celsius
 *
 * @retval 0 on success
 * @retval -ERANGE if the voltage is outside of the range of the inverse function
 * @retval -ENOTSUP if no devicetree node uses the type, its coefficients are not built then
 */
int thermocouple_its90_temperature(enum thermocouple_type type, double millivolts, double *celsius);

#endif /* ZEPHYR_DRIVERS_SENSOR_THERMOCOUPLE_THERMOCOUPLE_ITS90_H_ */
